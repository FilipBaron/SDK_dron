import time

from wut_control import Drone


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
    print("[1/6] Skanowanie w poszukiwaniu dronów...")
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
    motors_running = False

    try:
        print(f"\n[2/6] Łączenie z {uri}...")
        drone.connect(timeout=10.0)
        print("Połączono.")

        print("\n[3/6] Wykonywanie health checku...")
        health = drone.health_check()
        print(f"  Połączenie:     {health['connected']}")
        print(f"  Bateria:        {health['battery']:.2f} V")
        print(f"  Sensory:        {health['sensors']}")
        print(f"  Gotowy do lotu: {health['ready_to_fly']}")

        if not health["ready_to_fly"]:
            print("PRZERWANO: Dron nie przeszedł health checku.")
            return

        confirm_flight = input("\nCzy na pewno uruchomić start fizyczny (0.4 m)? [t/N]: ").strip().lower()
        if confirm_flight != "t":
            print("Anulowano start.")
            return

        print("\n[5/6] Start na wysokość 0.4 m...")
        in_air = True
        drone.takeoff(target_height=0.3, velocity=0.2)
        print("Zawis przez 4 sekundy...")
        time.sleep(4.0)

        print("\n[6/6] Lądowanie...")
        drone.land(velocity=0.2)
        in_air = False
        print("Wylądowano bezpiecznie.")

    except KeyboardInterrupt:
        print("\n[AWARIA] Przerwano przez Ctrl+C — natychmiastowe odcięcie silników!")
        drone.emergency_stop()
        in_air = False
        motors_running = False
    except Exception as exc:
        print(f"\n[BŁĄD] Wystąpił wyjątek podczas testu: {exc}")
        if motors_running:
            try:
                drone.stop_motors()
            except Exception:
                drone.emergency_stop()
        if in_air:
            print("Próba awaryjnego lądowania...")
            try:
                drone.land(velocity=0.2)
            except Exception:
                drone.emergency_stop()
    finally:
        if drone.is_connected():
            if motors_running:
                try:
                    drone.stop_motors()
                except Exception:
                    pass
            print("Rozłączanie z dronem...")
            drone.disconnect()
        print("Zakończono skrypt testowy.")


if __name__ == "__main__":
    main()