"""Recolha do dataset de trajetórias do EC66 (ficheiro único).

Fluxo, para cada ponto inicial gerado:
  1. posicionar : o robô vai (a partir de onde está) até ao ponto inicial          [gravado]
  2. para cada ponto final desse inicial:
       ida   : inicial -> final                                                    [gravado]
       volta : final -> inicial (para a próxima "ida" voltar a começar no inicial) [gravado]

Cada movimento fica num CSV próprio (episodios/ep_000001.csv) e há uma linha por movimento
em manifesto.csv (tipo, de onde partiu, para onde foi, como acabou, nº de amostras, ...).
Os pontos são gerados em GRAUS; o /joint_states publica em RADIANOS (o CSV de cada episódio
fica em radianos; o manifesto tem os pontos de partida e destino em graus).

Precisa de: terminal com o ROS ativado, simulador e digital twin abertos (com "connect 8055"),
e de ser corrido a partir da raiz do repositório (o caminho do planner é relativo).

Mini teste (~20 movimentos, alguns minutos):
    python3 smolVLA/dataset/recolher_dataset.py --n-bases 2 --n-vizinhos 1 --n-finais 2
Só contar movimentos, sem mexer no robô:
    python3 smolVLA/dataset/recolher_dataset.py --n-bases 2 --n-vizinhos 1 --n-finais 2 --dry-run
"""
import argparse
import csv
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.stats import qmc
from sensor_msgs.msg import JointState

# ======================================================================================
# 1) GERAÇÃO DE PONTOS (sem ROS, sem robô)
# ======================================================================================

# Limites em graus: interseção do manual (±175) com o modelo.
# Uma linha por junta: [mínimo, máximo]
limites = np.array([
    [-175.0, 175.0],   # joint1
    [-175.0, 0.0],     # joint2
    [-160.0, 160.0],   # joint3
    [-175.0, 175.0],   # joint4
    [-175.0, 175.0],   # joint5
    [-175.0, 175.0],   # joint6
])


def gerar_pontos(n_pontos, seed=0):
    """Devolve um array (n_pontos, 6) com configurações de juntas, em graus,
    espalhadas pelo espaço das juntas (Latin hypercube) e dentro dos limites."""
    sampler = qmc.LatinHypercube(d=6, seed=seed)
    amostra = sampler.random(n_pontos)   # valores entre 0 e 1, forma (n_pontos, 6)
    return qmc.scale(amostra, limites[:, 0], limites[:, 1])


def gerar_vizinhos(ponto, n_vizinhos, sigma=5.0, seed=0):
    """Devolve um array (n_vizinhos, 6) com pontos à volta de `ponto`,
    em graus, sempre dentro dos limites."""
    rng = np.random.default_rng(seed)
    ruido = rng.normal(0, sigma, (n_vizinhos, 6))
    vizinhos = ponto + ruido                                   # broadcasting
    return np.clip(vizinhos, limites[:, 0], limites[:, 1])


def gerar_iniciais(n_bases, n_vizinhos, sigma=5.0, seed=0):
    """Devolve (iniciais, base_id): cada base seguida dos seus vizinhos, e a que base pertence cada ponto."""
    bases = gerar_pontos(n_bases, seed)
    iniciais = []
    base_id = []
    for i, base in enumerate(bases):
        vizinhos = gerar_vizinhos(base, n_vizinhos, sigma, seed + i)
        iniciais.append(np.vstack([base, vizinhos]))
        base_id.extend([i] * (1 + n_vizinhos))
    return np.vstack(iniciais), np.array(base_id)


def gerar_finais(iniciais, n_finais, seed=0):
    """Devolve um array (len(iniciais), n_finais, 6): para cada ponto inicial,
    n_finais pontos finais dentro dos limites."""
    rng = np.random.default_rng(seed)
    size = (len(iniciais), n_finais, 6)
    return rng.uniform(limites[:, 0], limites[:, 1], size)


# ======================================================================================
# 2) GRAVADOR DO /joint_states
# ======================================================================================

# t = hora da amostra (segundos); depois posições (rad), velocidades (rad/s) e esforços (Nm)
CABECALHO = (
    ["t"]
    + [f"pos_j{i}" for i in range(1, 7)]
    + [f"vel_j{i}" for i in range(1, 7)]
    + [f"esf_j{i}" for i in range(1, 7)]
)


class Gravador(Node):
    """Nó ROS que escuta o /joint_states e vai guardando cada mensagem numa lista."""

    def __init__(self):
        super().__init__("gravador")
        self.amostras = []   # cada elemento: [t, 6 posições, 6 velocidades, 6 esforços]
        self.create_subscription(JointState, "/joint_states", self.ao_receber, qos_profile_sensor_data)

    def ao_receber(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        ordem = [msg.name.index(f"joint{i}") for i in range(1, 7)]   # garante a ordem joint1..joint6
        pos = [msg.position[k] for k in ordem]
        vel = [msg.velocity[k] for k in ordem]
        esf = [msg.effort[k] for k in ordem]
        self.amostras.append([t, *pos, *vel, *esf])


def guardar_csv(amostras, caminho):
    """Guarda as amostras num CSV, com o CABECALHO na primeira linha."""
    dados = np.array(amostras)   # forma (n_amostras, 19)
    np.savetxt(caminho, dados, delimiter=",", header=",".join(CABECALHO), comments="", fmt="%.6f")


# ======================================================================================
# 3) CICLO DE RECOLHA
# ======================================================================================

CAMPOS_MANIFESTO = (
    ["episodio", "tipo", "idx_inicial", "base_id", "idx_final"]
    + [f"start_j{i}" for i in range(1, 7)]     # onde o robô estava (graus), lido da 1.ª amostra
    + [f"goal_j{i}" for i in range(1, 7)]      # para onde foi mandado (graus)
    + ["codigo_planner", "n_amostras", "duracao_s", "ficheiro"]
)


def executar_e_gravar(no, goal_graus, planner, modelo, timeout_s):
    """Lança o planner com --execute e grava o /joint_states enquanto ele corre.
    Devolve (codigo_de_saida, amostras, texto_do_planner)."""
    no.amostras.clear()   # esquece o que se gravou antes
    cmd = [planner, "--model", modelo, "--goal", *[f"{g:.4f}" for g in goal_graus], "--execute"]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    inicio = time.time()
    try:
        while proc.poll() is None:            # enquanto o planner não terminou
            rclpy.spin_once(no, timeout_sec=0.01)
            if time.time() - inicio > timeout_s:
                proc.terminate()
                break
    finally:
        if proc.poll() is None:               # p.ex. Ctrl+C: não deixar o planner a correr
            proc.terminate()
    texto = proc.communicate()[0]
    return proc.returncode, list(no.amostras), texto


def mover(no, goal_graus, tipo, ctx):
    """Executa UM movimento, grava-o e regista-o no manifesto. Devolve (correu_bem, codigo_de_saida)."""
    ctx["episodio"] += 1
    ep = ctx["episodio"]
    for tentativa in range(3):
        codigo, amostras, texto = executar_e_gravar(
            no, goal_graus, ctx["planner"], ctx["modelo"], ctx["timeout"])
        if codigo == 1 and "no /joint_states" in texto:
            # o planner não chegou a receber a posição do robô: nada se moveu, tentar outra vez
            time.sleep(1.0)
            continue
        break

    ficheiro = ""
    duracao = 0.0
    start_graus = [""] * 6
    if amostras:
        dados = np.array(amostras)
        duracao = dados[-1, 0] - dados[0, 0]
        start_graus = np.degrees(dados[0, 1:7]).round(4).tolist()   # posições vêm em rad
    if codigo == 0 and amostras:
        ficheiro = f"ep_{ep:06d}.csv"
        guardar_csv(amostras, ctx["pasta_ep"] / ficheiro)
    else:
        (ctx["pasta_falhas"] / f"ep_{ep:06d}.txt").write_text(texto)   # para ver o que correu mal

    linha = {"episodio": ep, "tipo": tipo, **ctx["info"]}
    linha.update({f"start_j{i+1}": start_graus[i] for i in range(6)})
    linha.update({f"goal_j{i+1}": round(float(goal_graus[i]), 4) for i in range(6)})
    linha.update({"codigo_planner": codigo, "n_amostras": len(amostras),
                  "duracao_s": round(float(duracao), 2), "ficheiro": ficheiro})
    ctx["escritor"].writerow(linha)
    ctx["ficheiro_manifesto"].flush()

    ok = (codigo == 0 and len(amostras) > 0)
    print(f"  [{ep}] {tipo:<9} -> {'ok' if ok else 'FALHOU (código ' + str(codigo) + ')'}"
          f"  ({len(amostras)} amostras, {duracao:.1f} s)")
    ctx["resumo"][(tipo, ok)] = ctx["resumo"].get((tipo, ok), 0) + 1
    return ok, codigo


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n-bases", type=int, default=2)
    ap.add_argument("--n-vizinhos", type=int, default=1, help="vizinhos por base")
    ap.add_argument("--n-finais", type=int, default=2, help="finais por ponto inicial")
    ap.add_argument("--sigma", type=float, default=5.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--planner", default="./build/applications/planner/planner")
    ap.add_argument("--modelo", default="libraries/models/scene.xml")
    ap.add_argument("--timeout", type=float, default=60.0, help="limite por movimento (s)")
    ap.add_argument("--saida", default="smolVLA/dataset/saida")
    ap.add_argument("--dry-run", action="store_true", help="só mostra quantos movimentos haveria")
    args = ap.parse_args()

    iniciais, base_id = gerar_iniciais(args.n_bases, args.n_vizinhos, args.sigma, args.seed)
    finais = gerar_finais(iniciais, args.n_finais, args.seed)
    n_mov = len(iniciais) * (1 + 2 * args.n_finais)
    print(f"{len(iniciais)} pontos iniciais, {args.n_finais} finais cada -> {n_mov} movimentos "
          f"(estimativa grosseira: {n_mov * 8 / 60:.0f} min a ~8 s por movimento)")
    if args.dry_run:
        return

    pasta = Path(args.saida)
    pasta_ep = pasta / "episodios"
    pasta_falhas = pasta / "falhas"
    pasta_ep.mkdir(parents=True, exist_ok=True)
    pasta_falhas.mkdir(exist_ok=True)

    rclpy.init()
    no = Gravador()
    for _ in range(100):                      # esperar que o /joint_states comece a chegar
        rclpy.spin_once(no, timeout_sec=0.05)
        if no.amostras:
            break
    else:
        print("Não chega nada do /joint_states. Simulador e twin abertos? ROS ativado?")
        rclpy.shutdown()
        return

    with open(pasta / "manifesto.csv", "a", newline="") as fm:
        escritor = csv.DictWriter(fm, fieldnames=CAMPOS_MANIFESTO, lineterminator="\n")
        if fm.tell() == 0:
            escritor.writeheader()
        ctx = {"episodio": len(list(pasta_ep.glob("ep_*.csv"))) + len(list(pasta_falhas.glob("ep_*.txt"))),
               "planner": args.planner, "modelo": args.modelo, "timeout": args.timeout,
               "pasta_ep": pasta_ep, "pasta_falhas": pasta_falhas,
               "escritor": escritor, "ficheiro_manifesto": fm, "info": {}, "resumo": {}}
        try:
            for k, ini in enumerate(iniciais):
                print(f"Inicial {k + 1}/{len(iniciais)} (base {base_id[k]})")
                ctx["info"] = {"idx_inicial": k, "base_id": int(base_id[k]), "idx_final": ""}
                ok, _ = mover(no, ini, "posicionar", ctx)
                if not ok:
                    continue                      # não chegou ao inicial: salta este e os seus finais
                for j, fim in enumerate(finais[k]):
                    ctx["info"] = {"idx_inicial": k, "base_id": int(base_id[k]), "idx_final": j}
                    ok, codigo = mover(no, fim, "ida", ctx)
                    if not ok:
                        if codigo == 2:
                            continue              # destino inválido: o robô não saiu do inicial, tenta o próximo final
                        break                     # posição incerta: o próximo inicial volta a posicionar
                    ok, _ = mover(no, ini, "volta", ctx)
                    if not ok:
                        break
        except KeyboardInterrupt:
            print("\nInterrompido. O que já foi gravado fica guardado.")

    no.destroy_node()
    rclpy.shutdown()
    for tipo in ("posicionar", "ida", "volta"):
        n_ok = ctx["resumo"].get((tipo, True), 0)
        n_mau = ctx["resumo"].get((tipo, False), 0)
        print(f"  {tipo:<10} {n_ok} ok, {n_mau} falhados")
    print(f"Terminado. Resultados em {pasta}/ (manifesto.csv, episodios/, falhas/)")


if __name__ == "__main__":
    main()