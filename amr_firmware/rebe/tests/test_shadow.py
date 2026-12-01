import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "examples" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(ROOT / "examples"))
    spec.loader.exec_module(mod)
    return mod


def test_shadow_replay_never_transmits_and_evades(tmp_path):
    raw = tmp_path / "raw.jsonl"
    subprocess.run([sys.executable, str(ROOT / "examples" / "generar_log_sintetico.py"), str(raw)],
                   check=True, capture_output=True)
    ps = _load("prueba_sombra")
    P = ps.construir_parametros()
    ses = ps.correr_replay(P, raw, "virtual", tmp_path / "out")
    # the shadow interface has no port and nothing else can transmit
    assert not hasattr(ses.hw, "_ser")
    assert ses.hw.enviados == len(ses.master.log) > 400
    assert (tmp_path / "out" / "pasos.csv").exists() and (tmp_path / "out" / "eventos.json").exists()
    statuses = [s.mpc_status for s in ses.master.log]
    # the solver has a real-time limit; an occasional timeout uses the fallback by design
    assert sum(not s.startswith("solved") for s in statuses) <= 0.01 * len(statuses)
    states = [e[3] for e in ses.master.events if e[1] == "state"]
    assert "EVADE" in states                    # the virtual obstacle at (20, 0) is handled
    # estimation error vs. the simulator truth stays small
    V = np.load(str(raw) + ".verdad.npy")
    assert abs(ses.master.ekf.ctx.psi0 - 1.0) < 0.03          # heading offset recovered


def test_shadow_replay_without_perception(tmp_path):
    raw = tmp_path / "raw.jsonl"
    subprocess.run([sys.executable, str(ROOT / "examples" / "generar_log_sintetico.py"), str(raw)],
                   check=True, capture_output=True)
    ps = _load("prueba_sombra")
    ses = ps.correr_replay(ps.construir_parametros(), raw, "ninguna", tmp_path / "out")
    ps.reporte(ses)
    res = json.loads((tmp_path / "out" / "resumen.json").read_text())
    assert res["comandos_transmitidos"] == 0 and res["mpc_fallbacks"] <= 0.01 * res["pasos"]
    assert res["direccion_sistema_vs_humano"]["correlacion"] > 0.5
