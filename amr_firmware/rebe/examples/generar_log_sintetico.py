"""
Genera un raw.jsonl SINTÉTICO con el formato exacto del nodo de sensores (RP2040 + BNO055 +
encoder, JSON a 20 Hz) y un conductor humano simulado: acelera, cambia de carril a la
izquierda (~1.5 m) a los 8 s, se detiene a los 30 s y arranca a los 36 s.
Sirve para probar prueba_sombra.py sin el vehículo:

    python examples/generar_log_sintetico.py /tmp/raw.jsonl
    python examples/generar_log_sintetico.py /tmp/raw.jsonl --paro 12 16   # botón de paro 12-16 s
    python examples/prueba_sombra.py --replay /tmp/raw.jsonl --percepcion virtual
"""
from pathlib import Path
import json, math, sys
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebe.config import load_default_params
from rebe.sim import SimConfig, VehicleSim
from rebe.control.mapping import ActuatorCommand
P = load_default_params(); rng = np.random.default_rng(3)
# opcional: --paro T1 T2  simula el botón de emergencia (corta la potencia del motor) de T1 a T2
paro = (float(sys.argv[3]), float(sys.argv[4])) if len(sys.argv) >= 5 and sys.argv[2] == "--paro" else None
sim = VehicleSim(P, [], cfg=SimConfig(estop_on=paro[0], estop_off=paro[1]) if paro else None)
PPR, R, G = 10200, 0.28, 1.0
pulsos = 0.0; out = open(sys.argv[1], "w"); t_next = 0.0; verdad = []
def humano(t):
    # acelera, cambio de carril a la izquierda (~1.5 m) a los 8 s, se detiene a los 30 s, arranca a los 36 s
    y_obj = 0.0 if t < 8 else 1.5                     # cambio de carril a la izquierda a los 8 s
    delta = float(np.clip(0.4 * (y_obj - sim.Y) - 1.0 * sim.psi, -0.35, 0.35))
    steer = sim.mapper.steer_pct(delta)
    if t < 30 or t > 36:
        thr = 50 if sim.v < 1.0 else 38; brk = 0
    else:
        thr, brk = 0, 70
    return ActuatorCommand(steer, brk, thr, 1)
rc_cmd = None
while sim.t < 50:
    if sim.t >= t_next:
        rc_cmd = humano(sim.t)
        sim.apply(rc_cmd); t_next += 0.05
        # lo que el Intérprete retransmite en CAN (0x100/0x200/0x300/0x310/...) y la
        # retroalimentación del nodo de dirección (0x101), como lo vería prueba_sombra_rc.py
        rc = {"steer_pct": rc_cmd.steer_pct, "brake_pct": rc_cmd.brake_pct,
              "throttle_pct": rc_cmd.throttle_pct, "enable": 1, "reverse": 0, "high_gear": 0,
              "emerg_drive": 0, "emerg_steer": 0, "steer_fb_pct": sim.mapper.steer_pct(sim.delta)}
        out.write(json.dumps({"t": round(sim.t + 0.002, 4), "src": "rc", "data": rc}) + "\n")
        d = {"pulsos": int(pulsos), "dist": 0, "vel": 0, "ax": 0, "ay": 0, "az": 0,
             "gx": 0, "gy": 0, "gz": round(math.degrees(sim.yaw_rate + 0.01 + rng.normal(0, 0.02)), 4),
             "yaw": round(math.degrees(-(sim.psi + 1.0 + rng.normal(0, 0.03))) % 360, 2),
             "pitch": 0, "roll": 0, "timestamp": int(1000 * sim.t) + 123456}
        verdad.append((sim.t, sim.X, sim.Y, sim.psi, sim.v, sim.delta))
        out.write(json.dumps({"t": round(sim.t + 0.003, 4), "src": "sensores", "data": d}) + "\n")
    v0 = sim.v; sim.step()
    pulsos += (sim.v + rng.normal(0, 0.05)) * 0.005 * PPR * G / (2 * math.pi * R)
np.save(sys.argv[1] + ".verdad.npy", np.array(verdad)); out.close(); print("ok", sim.X, sim.Y)
