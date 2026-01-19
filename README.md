# Pendulum MPC Project with MuJoCo & Acados

Projekt zrealizowany w ramach zajęć ZNIMPRA. Celem było stworzenie symulacji wahadła, identyfikacja jego parametrów metodą najmniejszych kwadratów oraz zaprojektowanie sterownika predykcyjnego (MPC) do stabilizacji w górnym punkcie równowagi.

## Funkcjonalności

1.  **Symulacja Fizyczna (MuJoCo):**
    * Model pojedynczego wahadła zdefiniowany w XML.
    * Symulacja z wykorzystaniem integratora RK4.
2.  **Identyfikacja Systemów:**
    * Zbieranie danych z symulacji (wymuszenie losowe).
    * Analityczne wyprowadzenie modelu liniowego względem parametrów ($y = \Phi p$).
    * Estymacja parametrów (inercja, tłumienie, moment grawitacyjny) przy użyciu metody najmniejszych kwadratów.
3.  **Sterowanie MPC (Acados):**
    * Nieliniowy model predykcyjny (NMPC) w oparciu o zidentyfikowane parametry.
    * Rozwiązywanie problemu optymalizacji w czasie rzeczywistym (SQP RTI).
    * Stabilizacja wahadła w pozycji odwróconej (Swing-up stabilization).

## Technologie

* **Python**
* **MuJoCo** (Symulacja fizyki)
* **Acados** (Solver MPC)
* **CasADi** (Różniczkowanie automatyczne)
* **Docker** (Konteneryzacja środowiska)

## Instalacja i Uruchomienie (Docker)

Projekt wykorzystuje środowisko Docker, aby zapewnić powtarzalność wyników i wyeliminować problemy z instalacją solvera Acados.
Konfiguracja środowiska znajduje się w katalogu `docker/`, aby zachować porządek w projekcie.

### Krok 0: Struktura projektu
Upewnij się, że pliki z kodem (`.py`) są w głównym katalogu, a skrypty `.sh` w folderze `docker/`.

### Krok 1: Budowa obrazu (Build)
Najpierw należy zbudować obraz Dockera. W tym procesie automatycznie pobierane są wszystkie zależności, kompilowany jest solver **Acados** oraz instalowane są biblioteki Pythona (MuJoCo, CasADi). Wejdź do katalogu `docker` i zbuduj obraz:

```bash
./build.sh
```
### Krok 2: Uruchomienie kontenera
Po zbudowaniu obrazu uruchamiamy kontener. Skrypt ten zamontuje on główny katalog projektu (piętro wyżej) do ścieżki /mpc w kontenerze, dzięki czemu zmiany w plikach na komputerze są widoczne w środku.

```bash
./run.sh
```

### Krok 3: Wejście do środowiska
Logujemy się do działającego kontenera. Po wpisaniu tej komendy zostaniesz przeniesiony bezpośrednio do folderu /mpc, gdzie znajduje się gotowe, skonfigurowane środowisko z zainstalowanym Acados'em.

```bash
./enter.sh
```
Po wejściu znajdziesz się w folderze /mpc. Aby zobaczyć swoje pliki z kodem, po prostu wpisz:

```bash
ls -l
```


## Uruchamianie Symulacji
Będąc wewnątrz kontenera (po wykonaniu ./enter.sh), możesz od razu uruchomić skrypty:
1. Identyfikacja parametrów:Skrypt zbiera dane, oblicza parametry fizyczne i generuje wykresy weryfikacyjne.

```bash
python3 identify.py
```

2. Sterowanie MPC:Skrypt uruchamia symulację z zamkniętą pętlą sterowania, stabilizując wahadło.Bashpython3 mpc_run.py

```bash
python3 mpc_run.py
```

## Przykładowe Wyniki
1. Identyfikacja: Algorytm poprawnie zidentyfikował parametry fizyczne modelu (masa, długość, tarcie) z błędem bliskim zeru, co potwierdza zgodność modelu matematycznego z symulacją MuJoCo.

<p align="center">
  <img src="results/Identyfikacja_terminal.png" width="500" title="Wyniki identyfikacji V1">
</p>
<p align="center">
  <img src="results/identyfikacja_wyniki.png" width="600" title="Wyniki identyfikacji V2">
</p>

2. SterowanieSterownik MPC stabilizuje wahadło w pozycji pionowej ($q=\pi$) w czasie poniżej 1 sekundy, efektywnie kompensując grawitację.
<p align="center">
  <img src="results/mpc_wynik_terminal.png" width="400" title="Wyniki MPC V1">
</p>
<p align="center">
  <img src="results/mpc_wynik.png" width="600" title="Wyniki identyfikacji V2">
</p>