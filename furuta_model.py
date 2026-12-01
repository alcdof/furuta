"""
Pêndulo de Furuta: modelo, LQR, análise e simulação não linear.

Requisitos: Python 3.8+ com numpy, scipy e matplotlib
    pip install numpy scipy matplotlib

Preencha o dicionário P (marcado com TODO) e rode:
    python furuta_modelo.py
Opcional: coloque um CSV experimental (t, alpha_deg, theta_deg, u) em
'experimento.csv' para sobrepor com a simulação.

Convenção: alpha = 0 com o pêndulo na vertical PARA CIMA; theta = ângulo do braço.
Estados: x = [theta, alpha, theta_dot, alpha_dot]. Entrada: tensão V no motor.
"""
import numpy as np
import matplotlib.pyplot as plt
from scipy.linalg import solve_continuous_are, eigvals
from scipy.integrate import solve_ivp
import os

# ----------------------------------------------------------------------
# PARÂMETROS (TODO: substituir pelos valores medidos; unidades SI)
# Os valores abaixo são APENAS EXEMPLOS para o script rodar.
# ----------------------------------------------------------------------
P = dict(
    m=0.020,       # massa do pêndulo [kg]                       (balança)
    l=0.100,       # pivô -> centro de massa do pêndulo [m]       (régua/CAD)
    r=0.120,       # eixo do motor -> pivô do pêndulo [m]         (régua/CAD)
    Jcm=6.7e-5,    # inércia do pêndulo no CM [kg m^2]            (CAD)
    J0=2.0e-4,     # inércia do braço + rotor refletido [kg m^2]  (CAD + motor)
    b_theta=1e-4,  # atrito viscoso do braço [N m s/rad]          (ensaio)
    b_alpha=5e-6,  # atrito viscoso do pêndulo [N m s/rad]        (decaimento)
    # Motor com redução (GA25-370):
    N=1.0,         # redução (JÁ medida no eixo de saída: use N=1 e kt/ke no eixo de saída)
    R=5.0,         # resistência de armadura [ohm]                (multímetro)
    kt=0.05,       # constante de torque no eixo de saída [N m/A] (degrau/ensaio)
    ke=0.05,       # constante de fcem [V s/rad]                  (ke = V/omega em vazio)
    eta=0.8,       # eficiência da caixa                           (estimado)
    Vmax=12.0,     # saturação da tensão [V]
    Vdz=1.0,       # zona morta (tensão mínima que move o braço) [V] (ensaio)
    fc=0.003,      # atrito de Coulomb do braço [N m]             (ensaio)
    g=9.81,
    Ts=0.005,      # período de amostragem [s] (200 Hz)
)
# Pesos do LQR (TODO: ajustar por tentativa)
Q = np.diag([10.0, 100.0, 1.0, 1.0])
Rw = np.array([[1.0]])

# ----------------------------------------------------------------------
# MODELO
# ----------------------------------------------------------------------
def derivados(P):
    m, l, r = P["m"], P["l"], P["r"]
    Jp = P["Jcm"] + m * l**2
    Jt = P["J0"] + m * r**2
    D = Jt * Jp - (m * r * l) ** 2
    # Se N=1 considera-se kt, ke já no eixo de saída
    Kt = P["N"] * P["eta"] * P["kt"] / P["R"]
    Kw = P["N"] ** 2 * P["eta"] * P["kt"] * P["ke"] / P["R"]
    return Jp, Jt, D, Kt, Kw


def modelo_linear(P):
    m, l, r, g = P["m"], P["l"], P["r"], P["g"]
    Jp, Jt, D, Kt, Kw = derivados(P)
    beq, ba = P["b_theta"] + Kw, P["b_alpha"]
    A = np.array([
        [0, 0, 1, 0],
        [0, 0, 0, 1],
        [0, -(m**2) * r * l**2 * g / D, -Jp * beq / D, m * r * l * ba / D],
        [0, Jt * m * g * l / D, m * r * l * beq / D, -Jt * ba / D],
    ])
    B = np.array([[0], [0], [Jp * Kt / D], [-m * r * l * Kt / D]])
    C = np.array([[1, 0, 0, 0], [0, 1, 0, 0]])
    return A, B, C


def f_nao_linear(t, x, V, P):
    m, l, r, g = P["m"], P["l"], P["r"], P["g"]
    Jp, Jt, D, Kt, Kw = derivados(P)
    th, al, thd, ald = x
    s, c = np.sin(al), np.cos(al)
    tau = Kt * V - Kw * thd - P["b_theta"] * thd - P["fc"] * np.tanh(thd / 0.05)
    M = np.array([[Jt + Jp * s**2, m * r * l * c],
                  [m * r * l * c, Jp]])
    rhs = np.array([
        tau - 2 * Jp * s * c * thd * ald + m * r * l * s * ald**2,
        -P["b_alpha"] * ald + Jp * s * c * thd**2 + m * g * l * s,
    ])
    acc = np.linalg.solve(M, rhs)
    return [thd, ald, acc[0], acc[1]]


# ----------------------------------------------------------------------
# ANÁLISE
# ----------------------------------------------------------------------
def lqr(A, B, Q, R):
    X = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ X)
    return K


def controlavel(A, B):
    n = A.shape[0]
    Co = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    return np.linalg.matrix_rank(Co)


def observavel(A, C):
    n = A.shape[0]
    Ob = np.vstack([C @ np.linalg.matrix_power(A, i) for i in range(n)])
    return np.linalg.matrix_rank(Ob)


def margens(A, B, K):
    """Margens a partir de L(jw) = K (jwI - A)^-1 B (malha aberta na entrada da planta).
    Atenção: planta instável -> interprete com o critério de Nyquist no artigo."""
    w = np.logspace(-2, 3, 4000)
    I = np.eye(A.shape[0])
    L = np.array([(K @ np.linalg.solve(1j * wi * I - A, B)).item() for wi in w])
    mag, fase = np.abs(L), np.unwrap(np.angle(L))
    out = {"w": w, "L": L}
    # frequência de cruzamento de ganho (|L|=1)
    idx = np.where(np.diff(np.sign(mag - 1)))[0]
    out["wc"] = w[idx[0]] if len(idx) else None
    out["PM"] = (180 + np.degrees(fase[idx[0]]) ) % 360 if len(idx) else None
    # menor distância ao ponto -1 (robustez)
    out["dist_min"] = np.min(np.abs(1 + L))
    return out


# ----------------------------------------------------------------------
# SIMULAÇÃO (controlador discreto, ZOH, saturação e zona morta)
# ----------------------------------------------------------------------
def simular(P, K, x0, T=5.0, empurrao=None):
    """empurrao = (t_empurrao, delta_alpha_dot [rad/s]) opcional."""
    Ts = P["Ts"]
    n = int(T / Ts)
    x = np.array(x0, float)
    t_log, x_log, u_log = [], [], []
    for k in range(n):
        t = k * Ts
        if empurrao and abs(t - empurrao[0]) < Ts / 2:
            x[3] += empurrao[1]
        V = float(-K @ x)
        V = np.clip(V, -P["Vmax"], P["Vmax"])
        if abs(V) < P["Vdz"]:
            V = 0.0            # zona morta
        sol = solve_ivp(f_nao_linear, [0, Ts], x, args=(V, P), rtol=1e-8, atol=1e-10)
        x = sol.y[:, -1]
        t_log.append(t); x_log.append(x.copy()); u_log.append(V)
        if abs(x[1]) > np.pi / 2:   # pêndulo caiu
            break
    return np.array(t_log), np.array(x_log), np.array(u_log)


def main():
    A, B, C = modelo_linear(P)
    print("A =\n", np.round(A, 4)); print("B =\n", np.round(B.T, 4))
    print("Posto controlabilidade:", controlavel(A, B), "(precisa ser 4)")
    print("Posto observabilidade :", observavel(A, C), "(precisa ser 4)")
    print("Polos malha aberta    :", np.round(eigvals(A), 3))

    K = lqr(A, B, Q, Rw)
    print("\nK (LQR) =", np.round(K, 4))
    Acl = A - B @ K
    pcl = eigvals(Acl)
    print("Polos malha fechada   :", np.round(pcl, 3))
    print("Estável?", np.all(pcl.real < 0))

    mg = margens(A, B, K)
    print("wc [rad/s] =", mg["wc"], "| PM [graus] =", mg["PM"],
          "| min|1+L| =", round(mg["dist_min"], 3))

    # Código para colar no Arduino
    print("\n// Arduino: u = -(K0*theta + K1*alpha + K2*theta_dot + K3*alpha_dot)  [V]")
    for i, k in enumerate(K[0]):
        print(f"const float K{i} = {k:.5f}f;")

    # Simulação: condição inicial alpha = 5 graus
    x0 = [0, np.radians(5), 0, 0]
    t, x, u = simular(P, K, x0, T=5.0, empurrao=(2.5, 1.0))

    fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    ax[0].plot(t, np.degrees(x[:, 1]), label="Simulação"); ax[0].set_ylabel("Ângulo do pêndulo (°)")
    ax[1].plot(t, np.degrees(x[:, 0]), label="Simulação"); ax[1].set_ylabel("Ângulo do braço (°)")
    ax[2].plot(t, u, label="Simulação"); ax[2].set_ylabel("Tensão aplicada (V)"); ax[2].set_xlabel("Tempo (s)")

    if os.path.exists("experimento.csv"):
        d = np.genfromtxt("experimento.csv", delimiter=",", names=True)
        ax[0].plot(d["t"], d["alpha_deg"], "--", label="Experimento")
        ax[1].plot(d["t"], d["theta_deg"], "--", label="Experimento")
        ax[2].plot(d["t"], d["u"], "--", label="Experimento")
    for a in ax:
        a.grid(True); a.legend()
    plt.tight_layout(); plt.savefig("simulacao.png", dpi=200)
    print("\nFigura salva em simulacao.png")

    caiu = abs(x[-1, 1]) > np.pi / 2
    print("O pêndulo caiu?", caiu)
    print("Pico de tensão [V]:", np.max(np.abs(u)))


if __name__ == "__main__":
    main()