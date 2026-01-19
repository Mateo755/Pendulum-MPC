import mujoco
import mujoco_viewer
import numpy as np

class Pendulum():
    def __init__(self) -> None:
        self.dt = 0.01  # Zmieniono na 0.01 zgodnie z instrukcją PDF (było 0.001)
        self.b = 0.05   # Tłumienie
        self.l = 0.3    # Długość
        self.m = 1.     # Masa
        self.model, self.data = self.create_mujoco_model()
        
        # Inicjalizacja viewera (może wymagać X11 w Dockerze)
        try:
            self.viewer = mujoco_viewer.MujocoViewer(self.model, self.data)
        except Exception as e:
            print("Nie udało się uruchomić viewera (tryb headless):", e)
            self.viewer = None

    def create_mujoco_model(self):
        # Używamy parametrów self.l, self.m, self.b w f-stringu
        pendulum = f"""
        <mujoco>
        <option timestep="{self.dt}" integrator="RK4">
            <flag energy="enable"/>
        </option>

        <default>
            <joint type="hinge" axis="0 -1 0"/>
            <geom type="capsule" size=".02"/>
        </default>

        <worldbody>
            <light pos="0 -.4 1"/>
            <camera name="fixed" pos="0 -2 0.2" xyaxes="1 0 0 0 0 1"/>

            <body name="pendulum_body" pos="0 0 0">
                <joint name="joint0" damping="{self.b}"/>
                
                <geom name="link" fromto="0 0 0 0 0 {self.l}" rgba="0.0 0.5 0.8 1" mass="{self.m}"/>
            </body>
            </worldbody>

        <actuator>
            <motor name="my_motor" joint="joint0" gear="1"/>
        </actuator>
        </mujoco>
        """
        
        model = mujoco.MjModel.from_xml_string(pendulum)
        data = mujoco.MjData(model)
        return model, data

    def init_episode(self):
        mujoco.mj_resetData(self.model, self.data)
        # Opcjonalnie: lekki losowy start, żeby wahadło nie stało idealnie w pionie
        self.data.qpos[0] = np.random.uniform(-0.1, 0.1)

    def step_sim(self, u, render=False):
        self.data.ctrl[0] = u
        mujoco.mj_step(self.model, self.data)
        if render and self.viewer is not None and self.viewer.is_alive:
            self.viewer.render()

    def set_state(self, q, q_dot):
        self.data.qpos[0] = q
        self.data.qvel[0] = q_dot
        # Ważne: po ręcznym ustawieniu stanu warto przeliczyć dynamikę forward,
        # jeśli od razu chcemy czytać np. przyspieszenia
        mujoco.mj_forward(self.model, self.data)

    def get_state(self):
        # Zwraca [pozycja, prędkość]
        return np.array([self.data.qpos[0], self.data.qvel[0]])
    
    # Dodatkowa metoda pomocna przy identyfikacji (zwraca przyspieszenie)
    def get_acceleration(self):
        return self.data.qacc[0]