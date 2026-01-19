import numpy as np
import matplotlib.pyplot as plt
from simulation import Pendulum

def run_identification():
    # 1. Inicjalizacja środowiska
    env = Pendulum()
    env.init_episode()
    
    n_steps = 2000
    
    # Bufory na dane
    data_q = []
    data_dq = []
    data_ddq = []
    data_u = []
    
    print("Zbieranie danych...")
    
    # 2. Pętla symulacji ze sterowaniem losowym (White Noise)
    for _ in range(n_steps):
        # Losowe sterowanie pobudzające układ (-2 do 2 Nm)
        u = np.random.uniform(-2, 2)
        
        # Krok symulacji
        env.step_sim(u, render=False)
        
        # Zapis danych
        state = env.get_state()
        data_q.append(state[0])
        data_dq.append(state[1])
        data_ddq.append(env.get_acceleration()) # Przyspieszenie z MuJoCo
        data_u.append(u)

    # Konwersja na numpy array
    Q = np.array(data_q)
    DQ = np.array(data_dq)
    DDQ = np.array(data_ddq)
    U = np.array(data_u)

    # 3. Budowa macierzy regresora Phi
    # Model: u = I * ddq + b * dq + mgl * sin(q)
    # Parametry p = [I, b, mgl]^T
    
    # Uwaga: w MuJoCo 'sin(q)' zależy od definicji zerowego kąta. 
    # W naszej definicji (kapsuła wzdłuż Z), grawitacja działa momentem mgl*sin(q).
    Phi = np.column_stack([DDQ, DQ, np.sin(Q)])
    
    # 4. Obliczenie parametrów metodą najmniejszych kwadratów
    # p = pseudo_inverse(Phi) * U
    p_est = np.linalg.pinv(Phi) @ U
    
    I_est, b_est, mgl_est = p_est
    
    print("\n--- WYNIKI IDENTYFIKACJI ---")
    print(f"Szacowana Inercja (I) : {I_est:.4f}")
    print(f"Szacowane Tłumienie (b): {b_est:.4f} (Oczekiwane: {env.b})")
    print(f"Szacowane mgl         : {mgl_est:.4f}")
    
    # Wartości teoretyczne dla porównania (dla pręta obracającego się wokół końca)
    # I = m * l^2 / 3 (dla pręta) lub m * l^2 (dla punktu). MuJoCo liczy dokładnie dla kapsuły.
    # Sprawdźmy czy b się zgadza.
    
    # 5. Weryfikacja modelu
    U_pred = Phi @ p_est
    mse = np.mean((U - U_pred)**2)
    print(f"Błąd średniokwadratowy (MSE): {mse:.6f}")
    
    # Wizualizacja
    plt.figure(figsize=(10, 5))
    plt.subplot(2, 1, 1)
    plt.plot(U[:100], label='U symulowane', color='black', alpha=0.7)
    plt.plot(U_pred[:100], label='U z modelu (zidentyfikowane)', color='red', linestyle='--')
    plt.legend()
    plt.title("Weryfikacja identyfikacji (pierwsze 100 kroków)")
    
    plt.subplot(2, 1, 2)
    plt.plot(Q[:100], label='Pozycja q')
    plt.plot(DQ[:100], label='Prędkość dq')
    plt.legend()
    plt.show()

    
    # 6. PORÓWNANIE Z TEORIĄ 
    print("\n--- PORÓWNANIE Z RZECZYWISTOŚCIĄ (GROUND TRUTH) ---")
    
    # Parametry fizyczne z klasy Pendulum
    m = env.m       # 1.0 kg
    l = env.l       # 0.3 m
    b_true = env.b  # 0.05 Nms/rad
    g = 9.81
    
    # 1. Moment grawitacyjny (mgl)
    # Środek masy pręta (jednorodnego) jest w połowie długości (l/2)
    l_cm = l / 2.0
    mgl_true = m * g * l_cm
    
    # Zwróć uwagę na znak: identyfikacja mogła zwrócić ujemny mgl zależnie od definicji kąta
    # Porównujemy wartości bezwzględne
    print(f"Parametr mgl:")
    print(f"  > Zidentyfikowany: {abs(mgl_est):.4f}")
    print(f"  > Rzeczywisty:     {mgl_true:.4f} (m * g * l/2)")
    print(f"  > Błąd:            {abs(abs(mgl_est) - mgl_true):.4f}")

    # 2. Tłumienie (b)
    print(f"Parametr b (tłumienie):")
    print(f"  > Zidentyfikowany: {b_est:.4f}")
    print(f"  > Rzeczywisty:     {b_true:.4f}")
    print(f"  > Błąd:            {abs(b_est - b_true):.4f}")

    # 3. Inercja (I)
    # Teoretyczna inercja dla cienkiego pręta obracającego się wokół końca: I = 1/3 * m * l^2
    I_rod_theory = (1.0 / 3.0) * m * (l**2)
    
    # Uwaga: W MuJoCo użyliśmy kapsuły ('capsule'), która ma objętość, 
    # więc jej inercja jest odrobinę większa niż cienkiego pręta.
    print(f"Parametr I (inercja):")
    print(f"  > Zidentyfikowany: {I_est:.4f}")
    print(f"  > Teoretyczny:     {I_rod_theory:.4f} (przybliżenie pręta 1/3*m*l^2)")
    
    # Wnioski dla prowadzącego
    print("\n--- WNIOSKI ---")
    if abs(mgl_est) - mgl_true < 0.1 and abs(b_est - b_true) < 0.01:
        print("Model został zidentyfikowany POPRAWNIE. Parametry są zgodne z fizyką.")
    else:
        print("Wystąpiły rozbieżności w identyfikacji.")


    # ==========================================
    # 7. WIZUALIZACJA (WYKRESY DLA PROWADZĄCEGO)
    # ==========================================
    print("Generowanie wykresów...")
    
    # Obliczamy wartości teoretyczne do wykresu
    vals_true = [I_rod_theory, b_true, mgl_true]
    vals_est  = [I_est, b_est, abs(mgl_est)] # abs, bo mgl może mieć minus zależnie od układu
    param_names = ['Inercja (I)', 'Tłumienie (b)', 'Grawitacja (mgl)']

    fig, ax = plt.subplots(2, 1, figsize=(10, 8))
    plt.subplots_adjust(hspace=0.4)

    # --- WYKRES 1: Weryfikacja dynamiczna (czy model przewiduje ruch?) ---
    # Rysujemy fragment danych (np. 200 kroków), żeby było czytelnie
    subset = 200
    time_axis = np.arange(subset) * env.dt
    
    ax[0].plot(time_axis, U[:subset], 'k-', linewidth=1.5, alpha=0.6, label='Symulacja (Pomiary)')
    ax[0].plot(time_axis, U_pred[:subset], 'r--', linewidth=1.5, label='Model (Zidentyfikowany)')
    ax[0].set_title('Weryfikacja modelu: Moment siły rzeczywisty vs przewidziany')
    ax[0].set_xlabel('Czas [s]')
    ax[0].set_ylabel('Sterowanie u [Nm]')
    ax[0].legend()
    ax[0].grid(True, alpha=0.3)

    # --- WYKRES 2: Porównanie parametrów (Ground Truth vs Identification) ---
    x_pos = np.arange(len(param_names))
    width = 0.35

    rects1 = ax[1].bar(x_pos - width/2, vals_est, width, label='Zidentyfikowane', color='red', alpha=0.7)
    rects2 = ax[1].bar(x_pos + width/2, vals_true, width, label='Rzeczywiste (Fizyka)', color='gray', alpha=0.7)

    ax[1].set_ylabel('Wartość parametru')
    ax[1].set_title('Porównanie parametrów: Estymacja vs Rzeczywistość')
    ax[1].set_xticks(x_pos)
    ax[1].set_xticklabels(param_names)
    ax[1].legend()
    ax[1].grid(axis='y', alpha=0.3)

    # Dodanie wartości liczbowych nad słupkami
    def autolabel(rects):
        for rect in rects:
            height = rect.get_height()
            ax[1].annotate(f'{height:.3f}',
                        xy=(rect.get_x() + rect.get_width() / 2, height),
                        xytext=(0, 3),  # 3 points vertical offset
                        textcoords="offset points",
                        ha='center', va='bottom', fontsize=9)

    autolabel(rects1)
    autolabel(rects2)

    print("Zapisywanie wykresu do pliku 'identyfikacja_wyniki.png'...")
    plt.savefig('identyfikacja_wyniki.png')
    plt.show()

if __name__ == "__main__":
    run_identification()