"""Worker-side bridge between the relative controller and the vendor speed session."""

from .relative_controller import Controller, Limits
from .relative_feedback import Feedback


def subscribe(confidence_min):
    feedback = Feedback(confidence_min)
    try:
        import odometry
        if odometry.has_odom_dev():
            odometry.odom_state(feedback.on_odom)
    except Exception:
        pass  # Laser localization can supply pose and velocity independently.
    try:
        import localization

        if localization.has_location_dev():
            localization.loc_state(feedback.on_loc)
    except Exception:
        pass  # The per-action selector can still use odometry.
    return feedback


def run_relative(worker, move_id, stop, request):
    session = worker._session
    limits = Limits(**request["limits"])
    emit = worker._emit
    feedback = worker.relative_feedback
    controller = Controller(
        feedback,
        limits,
        session._clock,
        session._sleep,
        session.send_velocity,
        stop.is_set,
        worker._blocked,
        lambda result: emit({"event": "relative_progress", "id": move_id, "result": result}),
        session._period,
    )
    emit({"event": "move_started", "id": move_id})
    status, result = "error", controller.result("feedback_unavailable")
    acquired = False
    try:
        # Wait briefly for two distinct samples before acquiring control.
        until = session._clock() + 1.0
        while not feedback.snapshot() and session._clock() < until and not stop.is_set():
            session._sleep(session._period)
        if stop.is_set():
            status, result = "cancelled", controller.result("cancelled")
        elif worker._blocked(starting=False) or worker.exception_level is None:
            result = controller.result("chassis_exception")
        elif feedback.snapshot():
            acquired, why = session._acquire(stop)
            if acquired:
                emit({"event": "move_acquired", "id": move_id})
                status, result = controller.run(
                    request["x_m"],
                    request["y_m"],
                    request["yaw_deg"],
                    request["lateral"],
                    request["duration_s"],
                )
            else:
                # A timed-out vendor acquire may still have reserved control.
                try:
                    session._nav.close_third_speed_ctrl()
                except Exception:
                    pass
                status = "cancelled" if stop.is_set() else "error"
                result = controller.result("cancelled" if stop.is_set() else "acquisition_failed")
                result["message"] = why
    except Exception as exc:
        status, result = "error", controller.result("controller_error")
        result["message"] = str(exc)
    finally:
        if result["stop_reason"] == "chassis_exception":
            result.update(worker.blocking_exception)
        if acquired:
            session.zero_and_release()
    emit({"event": "move_done", "id": move_id, "status": status, "relative_result": result})
