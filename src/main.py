"""VORA voice entrypoint. Safe by default; no Pico needed for dry run."""
from speech_recognition import listen_live, load_model
from voice_router import route_voice_command
from stage9_microphone_preview import preview_voice_station
import json
from stage9_voice_adapter import translate_voice_command
from robot_controller import connect_pico, execute_command, disconnect_pico, format_command
from pico_safety import check_readiness, check_motion_complete

MODEL_PATH = "models/vosk-model-small-en-us-0.15"
DEVICE = 0
PICO_PORT = "/dev/ttyACM0"
ENABLE_MOVEMENT = False  # Keep disabled until full physical integration and calibration.


def main():
    if ENABLE_MOVEMENT:
        raise RuntimeError(
            "Stage 9 voice integration is review-only. Disable the legacy voice-to-Pico "
            "path until a single-controller execution service is validated."
        )
    connected = False
    communication_fault = False
    stop_attempted = False
    try:
        if ENABLE_MOVEMENT:
            connected = connect_pico(PICO_PORT)
            if not connected:
                return
            if not execute_command("PING"):
                print("Pico protocol check failed")
                return
            status = execute_command("STATUS")
            ready, reasons = check_readiness(status)
            if not ready:
                print("Pico not ready for voice movement:")
                for reason in reasons:
                    print(" -", reason)
                return
        else:
            print("DRY RUN: Pico not required; motors will not move")
        model = load_model(MODEL_PATH)
        for text in listen_live(model, device=DEVICE):
            print("Heard:", text)
            routed = route_voice_command(text)
            instruction = routed["instruction"]
            command = instruction["command"]
            print("Command mode:", routed["mode"])
            # Stage 9 intent adapter: review only; no controller or serial is opened.
            try:
                stage9_request = translate_voice_command(routed)
                print("Stage 9 intent (NOT EXECUTED):", stage9_request)
            except (ValueError, ImportError, FileNotFoundError, KeyError) as exc:
                print("Stage 9 intent rejected:", exc)
            if command == "UNKNOWN":
                print("Ignored: unknown phrase")
                continue
            if command == "STOP":
                print("STOP recognized")
                if connected:
                    stop_attempted = True
                    result = execute_command("STOP")
                    if result:
                        print("Pico acknowledged STOP.")
                    else:
                        communication_fault = True
                        print("WARNING: STOP was not acknowledged.")
                        print("Physical motion state is UNKNOWN.")
                break
            if command == "GO_TO_POSITION":
                # Use the existing Stage 9 mathematical planner, NOT the old
                # position-only IK output. Hypothetical preview; no Pico I/O.
                try:
                    result = preview_voice_station(text)
                    print("STAGE 9 OFFLINE PATH PREVIEW (NOT EXECUTED):")
                    print(json.dumps(result, indent=2))
                except (ValueError, TypeError, KeyError, RuntimeError,
                        FileNotFoundError, ImportError) as exc:
                    print("Stage 9 offline preview rejected:", exc)
                continue
            message = format_command(command, angle=instruction["angle"], speed=instruction["speed"])
            if message is None:
                print("Rejected/unsupported:", instruction)
                continue
            print("DRY RUN:" if not connected else "Pico request:", message)
            if connected:
                if communication_fault:
                    print("Movement locked: previous communication failure.")
                    continue

                status = execute_command("STATUS")

                if not status:
                    communication_fault = True
                    print("COMMUNICATION SAFETY LOCK ACTIVATED.")
                    print("Pico status unavailable; movement blocked.")
                    continue

                complete, motion_reasons = check_motion_complete(status)
                if not complete:
                    print("Movement blocked:",
                          "; ".join(motion_reasons))
                    continue

                ready, reasons = check_readiness(status)
                if not ready:
                    print("Movement blocked:", "; ".join(reasons))
                    continue

                result = execute_command(
                    command,
                    angle=instruction["angle"],
                    speed=instruction["speed"]
                )

                if not result:
                    communication_fault = True
                    print("COMMUNICATION SAFETY LOCK ACTIVATED.")
                    print("Movement state may be unknown.")
                    print("No further actuator commands will be accepted.")
    except KeyboardInterrupt:
        print("Interrupted")
    finally:
        if connected:
            if not stop_attempted:
                result = execute_command("STOP")
                if not result:
                    print("WARNING: Shutdown STOP was not acknowledged.")
                    print("Physical motion state is UNKNOWN.")
            disconnect_pico()


if __name__ == "__main__":
    main()
