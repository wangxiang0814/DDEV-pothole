from __future__ import annotations

import csv
import ctypes
import os
from contextlib import nullcontext
from pathlib import Path
from typing import Any, Callable, Dict, Sequence, Tuple

from .solver_api import _decode_message, parse_simfile, solver_input_name


Vector4 = Tuple[float, float, float, float]


def signed_pulse(
    time_s: float,
    corner_index: int,
    amplitude: float,
    start_s: float,
    stop_s: float,
) -> Vector4:
    if corner_index not in range(4):
        raise ValueError("corner_index must be 0..3 in FL,FR,RL,RR order")
    values = [0.0, 0.0, 0.0, 0.0]
    if start_s <= time_s < stop_s:
        values[corner_index] = float(amplitude)
    return tuple(values)  # type: ignore[return-value]


def run_stepwise(
    simfile: Path,
    command: Callable[[float, Sequence[float]], Sequence[float]],
    csv_path: Path | None,
    import_names: Sequence[str],
    export_names: Sequence[str],
    log_decimation: int = 20,
    stop_at_s: float | None = None,
    stop_when: Callable[[float], bool] | None = None,
    demonstration_dir: Path | None = None,
    transition_sink: Callable[[float, float, Sequence[float], Sequence[float], Sequence[float]], None] | None = None,
    log_sink: Callable[[float, Sequence[float], Sequence[float]], None] | None = None,
    transition_every_step: bool = False,
) -> Dict[str, Any]:
    """Integrate a TruckSim case step by step with an external controller.

    ``stop_at_s`` caps the loop below the model's configured ``TSTOP`` (used by
    short diagnostic runs such as the static calibration).  The solver is always
    terminated through ``vs_terminate_run`` so a capped run leaves a valid,
    animatable history file.
    ``stop_when`` can end a completed controller cycle after its own dwell.
    """
    simfile = Path(simfile).resolve()
    parsed = parse_simfile(simfile)
    dll_path = Path(parsed["DLLFILE"])
    if len(import_names) != int(parsed.get("PORTS_IMP", len(import_names))):
        raise ValueError("import_names length does not match PORTS_IMP")
    if len(export_names) != int(parsed.get("PORTS_EXP", len(export_names))):
        raise ValueError("export_names length does not match PORTS_EXP")
    if csv_path is not None:
        csv_path = Path(csv_path)
        csv_path.parent.mkdir(parents=True, exist_ok=True)

    previous_directory = Path.cwd()
    t_current = 0.0
    status = 1
    rows_written = 0
    stopped_when = False
    initialized = False
    terminated = False
    recorder = None
    recording_error = None

    def disable_recorder(exc):
        nonlocal recorder, recording_error
        recording_error = repr(exc)
        if recorder is not None:
            try:
                recorder.close()
            except Exception:
                pass
        recorder = None
    try:
        dll = ctypes.cdll.LoadLibrary(str(dll_path))
        dll.vs_set_opt_error_dialog.argtypes = [ctypes.c_int]
        dll.vs_set_opt_error_dialog(0)
        dll.vs_get_error_message.argtypes = []
        dll.vs_get_error_message.restype = ctypes.c_char_p
        dll.vs_read_configuration.argtypes = [
            ctypes.c_char_p,
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ]
        dll.vs_copy_export_vars.argtypes = [ctypes.POINTER(ctypes.c_double)]
        dll.vs_integrate_io.argtypes = [
            ctypes.c_double, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double)
        ]
        dll.vs_integrate_io.restype = ctypes.c_int
        dll.vs_terminate_run.argtypes = [ctypes.c_double]

        n_import, n_export = ctypes.c_int(), ctypes.c_int()
        t_start, t_stop, t_step = ctypes.c_double(), ctypes.c_double(), ctypes.c_double()
        os.chdir(str(simfile.parent))
        dll.vs_read_configuration(
            solver_input_name(simfile), ctypes.byref(n_import), ctypes.byref(n_export),
            ctypes.byref(t_start), ctypes.byref(t_stop), ctypes.byref(t_step)
        )
        initialized = True
        if n_import.value != len(import_names) or n_export.value != len(export_names):
            dll.vs_terminate_run(t_start)
            terminated = True
            raise ValueError(
                "solver I/O sizes %d/%d do not match contract %d/%d"
                % (n_import.value, n_export.value, len(import_names), len(export_names))
            )
        imports = (ctypes.c_double * n_import.value)()
        exports = (ctypes.c_double * n_export.value)()
        dll.vs_copy_export_vars(exports)
        if demonstration_dir is not None:
            try:
                from .demonstration.recording import TransitionRecorder
                recorder = TransitionRecorder(demonstration_dir, import_names, export_names)
            except Exception as exc:
                disable_recorder(exc)
        t_current = t_start.value
        limit_s = t_stop.value if stop_at_s is None else min(t_stop.value, float(stop_at_s))
        if limit_s <= t_start.value:
            raise ValueError("stop_at_s must be greater than the configured TSTART")
        fieldnames = ["time_s"] + ["imp_" + name for name in import_names] + ["exp_" + name for name in export_names]
        with (csv_path.open("w", encoding="utf-8", newline="") if csv_path is not None else nullcontext()) as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames) if stream is not None else None
            if writer is not None:
                writer.writeheader()
            step_index = 0
            status = 0
            while status == 0 and t_current < limit_s:
                t_before = t_current
                t_current = min(limit_s, t_current + t_step.value)
                values = tuple(float(value) for value in command(t_current, tuple(exports)))
                if len(values) != n_import.value:
                    raise ValueError("command returned %d values, expected %d" % (len(values), n_import.value))
                for index, value in enumerate(values):
                    imports[index] = value
                if recorder is not None:
                    try:
                        recorder.append(t_before, t_current, tuple(exports), values)
                    except Exception as exc:
                        disable_recorder(exc)
                before = tuple(exports) if transition_sink is not None else ()
                status = int(dll.vs_integrate_io(ctypes.c_double(t_current), imports, exports))
                if transition_sink is not None and (transition_every_step or
                        step_index % max(1, log_decimation) == 0 or status != 0):
                    transition_sink(t_before, t_current, before, values, tuple(exports))
                if log_sink is not None and (step_index % max(1, log_decimation) == 0 or status != 0):
                    log_sink(t_current, values, tuple(exports))
                if writer is not None and (step_index % max(1, log_decimation) == 0 or status != 0):
                    row = {"time_s": "%.9g" % t_current}
                    row.update({"imp_" + name: "%.9g" % imports[i] for i, name in enumerate(import_names)})
                    row.update({"exp_" + name: "%.9g" % exports[i] for i, name in enumerate(export_names)})
                    writer.writerow(row)
                    rows_written += 1
                step_index += 1
                if status == 0 and stop_when is not None and stop_when(t_current):
                    stopped_when = True
                    break
        if recorder is not None:
            try:
                recorder.finish(t_current, tuple(exports))
            except Exception as exc:
                disable_recorder(exc)
        dll.vs_terminate_run(ctypes.c_double(t_current))
        terminated = True
        reached_limit = t_current >= limit_s - 1.5 * t_step.value
        reached_configured = t_current >= t_stop.value - 1.5 * t_step.value
        return {
            # Reaching the integration limit is success.  When the loop is capped
            # early the solver has not signalled its own end, so the raw solver
            # status alone cannot be the completion criterion.
            "status": "COMPLETED" if reached_limit or stopped_when else "TERMINATED",
            "solver_status": status,
            "solver_signalled_end": status != 0,
            "final_time_s": t_current,
            "configured_stop_s": t_stop.value,
            "capped_at_s": stop_at_s,
            "reached_configured_stop": reached_configured,
            "stopped_on_controller_complete": stopped_when,
            "rows_written": rows_written,
            "csv": str(csv_path),
            "error_message": _decode_message(dll.vs_get_error_message()),
            **({'demonstration_recording': {
                'status': 'ERROR' if recording_error else 'COMPLETE',
                'error': recording_error}} if demonstration_dir is not None else {}),
        }
    finally:
        try:
            if recorder is not None:
                try:
                    recorder.close()
                except Exception:
                    # Recording cleanup must never skip native termination.
                    pass
            if initialized and not terminated:
                dll.vs_terminate_run(ctypes.c_double(t_current))
        finally:
            os.chdir(str(previous_directory))
