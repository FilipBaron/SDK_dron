import time

from wut_control import Drone

CONNECT_TIMEOUT_S = 10.0
TARGET_HEIGHT_M = 0.3
FLIGHT_VELOCITY_MPS = 0.2
HOVER_DURATION_S = 4.0


def select_device(devices: list[str]) -> str | None:
    print("\nZnalezione urządzenia:")
    for idx, uri in enumerate(devices, start=1):
        print(f"  [{idx}] {uri}")

    while True:
        choice = input(f"Wybierz numer urządzenia (1-{len(devices)}) lub 'q' aby wyjść: ").strip()
        if choice.lower() == "q":
            return None

        if choice.isdigit():
            index = int(choice) - 1
            if 0 <= index < len(devices):
                return devices[index]

        print("Nieprawidłowy wybór. Podaj poprawny numer z listy.")


def main() -> None:
    print("[1/5] Skanowanie w poszukiwaniu dronów...")
    devices = Drone.scan_for_devices()
    if not devices:
        print("Nie znaleziono żadnych dronów. Sprawdź Crazyradio i zasilanie drona.")
        return

    uri = select_device(devices)
    if not uri:
        print("Anulowano wybór urządzenia.")
        return

    drone = Drone(uri=uri)
    in_air = False

    try:
        print(f"\n[2/5] Łączenie z {uri}...")
        drone.connect(timeout=CONNECT_TIMEOUT_S)
        print("Połączono.")

        print("\n[3/5] Wykonywanie health checku...")
        health = drone.health_check()
        print(f"  Połączenie:     {health['connected']}")
        print(f"  Bateria:        {health['battery']:.2f} V")
        print(f"  Sensory:        {health['sensors']}")
        print(f"  Gotowy do lotu: {health['ready_to_fly']}")

        if not health["ready_to_fly"]:
            print("PRZERWANO: Dron nie przeszedł health checku.")
            return

        confirm_flight = (
            input(f"\nCzy na pewno uruchomić start fizyczny ({TARGET_HEIGHT_M:.2f} m)? [t/N]: ")
            .strip()
            .lower()
        )
        if confirm_flight != "t":
            print("Anulowano start.")
            return

        print(f"\n[4/5] Start na wysokość {TARGET_HEIGHT_M:.2f} m ({FLIGHT_VELOCITY_MPS:.2f} m/s)")
        in_air = True
        drone.takeoff(target_height=TARGET_HEIGHT_M, velocity=FLIGHT_VELOCITY_MPS)
        print(f"Zawis przez {HOVER_DURATION_S:g} s...")
        time.sleep(HOVER_DURATION_S)

        print(f"\n[5/5] Lądowanie ({FLIGHT_VELOCITY_MPS:.2f} m/s)...")
        drone.land(velocity=FLIGHT_VELOCITY_MPS)
        in_air = False
        print("Wylądowano bezpiecznie.")

    except KeyboardInterrupt:
        if drone.is_connected():
            print("\n[AWARIA] Przerwano przez Ctrl+C — natychmiastowe odcięcie silników!")
            drone.emergency_stop()
        else:
            print("\nPrzerwano przez użytkownika (Ctrl+C).")
        in_air = False
    except Exception as exc:
        print(f"\n[BŁĄD] Wystąpił wyjątek podczas testu: {exc}")
        if in_air and drone.is_connected():
            print("Próba awaryjnego lądowania...")
            try:
                drone.land(velocity=FLIGHT_VELOCITY_MPS)
            except Exception:
                print("Lądowanie awaryjne nie powiodło się — odcięcie silników!")
                drone.emergency_stop()
            finally:
                in_air = False
    finally:
        if drone.is_connected():
            print("Rozłączanie z dronem...")
            drone.disconnect()
        print("Zakończono skrypt testowy.")


if __name__ == "__main__":
    main()
