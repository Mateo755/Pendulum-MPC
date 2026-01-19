import os
import numpy as np
import mujoco
from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
import casadi as cs
from simulation import Pendulum
import matplotlib.pyplot as plt

# --- KONFIGURACJA MODELU CASADI (ZIDENTYFIKOWANE PARAMETRY) ---
def export_pendulum_model():
    model = AcadosModel()
    model.name = 'pendulum_ode'

    # Zidentyfikowane parametry (z Twojego wyniku)
    I_val = 0.0315
    b_val = 0.05
    mgl_val = -1.4715  # Znak z identyfikacji

    # Stany i sterowanie
    q = cs.SX.sym('q')
    dq = cs.SX.sym('dq')
    x = cs.vertcat(q, dq)
    u = cs.SX.sym('u')
    
    # Równania dynamiki: u = I*ddq + b*dq + mgl*sin(q)
    # Zatem: ddq = (u - b*dq - mgl*sin(q)) / I
    ddq = (u - b_val * dq - mgl_val * cs.sin(q)) / I_val
    
    # x_dot = [dq, ddq]
    x_dot = cs.vertcat(dq, ddq)
    f_expl = x_dot

    model.f_impl_expr = x_dot - f_expl
    model.f_expl_expr = f_expl
    model.x = x
    model.u = u
    model.p = [] # Brak zewnętrznych parametrów zmiennych w czasie
    
    return model

# --- KONFIGURACJA SOLVERA ACADOS ---
def create_ocp_solver():
    ocp = AcadosOcp()
    model = export_pendulum_model()
    ocp.model = model

    # Horyzont predykcji
    Tf = 1.0       # Horyzont czasowy (1 sekunda)
    N = 40         # Liczba kroków w horyzoncie
    
    # POPRAWKA 1: Użycie nowszego API dla N (usuwa warning)
    ocp.solver_options.N_horizon = N
    ocp.solver_options.tf = Tf

    # Cel sterowania: Górne położenie równowagi
    target_q = np.pi 
    
    # Wagi kosztu
    Q_mat = np.diag([10.0, 0.1])  # [q, dq]
    R_mat = np.diag([0.01])       # [u]

    # --- POPRAWKA 2: Definicja typu kosztu dla kroku końcowego (_e) ---
    ocp.cost.cost_type = 'NONLINEAR_LS'
    ocp.cost.cost_type_e = 'NONLINEAR_LS'  # <--- TEGO BRAKOWAŁO

    # Macierze wag
    ocp.cost.W = np.block([
        [Q_mat, np.zeros((2, 1))],
        [np.zeros((1, 2)), R_mat]
    ])
    
    # Waga końcowa (tylko dla stanu, bo na końcu nie ma sterowania u)
    ocp.cost.W_e = Q_mat * 10

    # Referencja (chcemy q=Pi, dq=0, u=0)
    y_ref = np.array([target_q, 0.0, 0.0])
    ocp.cost.yref = y_ref
    ocp.cost.yref_e = y_ref[:2] # Referencja końcowa (tylko stan)

    # Równania symboliczne kosztu
    # Krok pośredni: y = [x, u]
    ocp.model.cost_y_expr = cs.vertcat(model.x, model.u)
    # Krok końcowy: y_e = [x]
    ocp.model.cost_y_expr_e = model.x

    # Ograniczenia (Constraints)
    F_max = 5.0
    ocp.constraints.lbu = np.array([-F_max])
    ocp.constraints.ubu = np.array([+F_max])
    ocp.constraints.idxbu = np.array([0])
    
    # --- Definicja ograniczeń dla stanu początkowego (x0) ---
    ocp.constraints.x0 = np.array([0.0, 0.0]) # Wartość placeholder, nadpisana w pętli głównej
    # Acados automatycznie ustawi idxbx_0 na [0, 1], co pozwoli użyć solver.set(0, "lbx", ...)
    # --------------------------------------------------------------------

    # Opcje solvera
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    ocp.solver_options.integrator_type = 'ERK'
    ocp.solver_options.nlp_solver_type = 'SQP_RTI' 

    # Generowanie solvera
    solver = AcadosOcpSolver(ocp, json_file='acados_ocp.json')
    return solver


# --- ZAKTUALIZOWANA GŁÓWNA PĘTLA SYMULACJI (Z WYKRESEM) ---
def main():
    # 1. Inicjalizacja środowiska i solvera
    env = Pendulum()
    env.init_episode()
    solver = create_ocp_solver()
    
    # Start: odchylenie od pionu
    start_q = np.pi - 0.5 
    env.set_state(start_q, 0.0)
    
    N_sim = 500
    
    # Bufory na dane do wykresu
    sim_q = []
    sim_u = []
    sim_t = []
    
    print("Start sterowania MPC...")
    
    for i in range(N_sim):
        current_state = env.get_state()
        
        # Zapis danych
        sim_q.append(current_state[0])
        sim_t.append(i * env.dt)
        
        # MPC
        solver.set(0, "lbx", current_state)
        solver.set(0, "ubx", current_state)
        
        status = solver.solve()
        if status != 0:
            print(f"Acados warning: {status}")SS

        u_opt = solver.get(0, "u")
        sim_u.append(u_opt[0])
        
        # Symulacja
        env.step_sim(u_opt[0], render=False) # render=False dla szybkości (i tak robimy wykres)

        if i % 50 == 0:
            print(f"Step {i}: q={current_state[0]:.2f} (Target: {np.pi:.2f}), u={u_opt[0]:.2f}")

    # --- RYSOWANIE WYKRESU ---
    print("Generowanie wykresu końcowego 'mpc_wynik.png'...")
    
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
    
    # Wykres pozycji
    ax1.plot(sim_t, sim_q, label='Pozycja q', linewidth=2)
    ax1.axhline(y=np.pi, color='r', linestyle='--', label='Cel (Pi)')
    ax1.set_ylabel('Kąt [rad]')
    ax1.set_title('Stabilizacja wahadła (MPC)')
    ax1.legend()
    ax1.grid(True)
    
    # Wykres sterowania
    ax2.plot(sim_t, sim_u, label='Sterowanie u', color='orange', linewidth=2)
    ax2.set_ylabel('Moment [Nm]')
    ax2.set_xlabel('Czas [s]')
    ax2.legend()
    ax2.grid(True)
    
    plt.savefig('mpc_wynik.png')
    print("Gotowe! Wykres zapisany.")

if __name__ == '__main__':
    main()
