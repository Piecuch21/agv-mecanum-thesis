# Katalog grafik i wykresów do pracy inżynierskiej (`thesis/rysunki/`)

Wrzuć tutaj zdjęcia i zrzuty ekranu (wykresy `.pdf` zostaną wygenerowane automatycznie przez `pc_app/analyze_logs.py`):

## Zdjęcia i zrzuty ekranu (do dodania ręcznie)
- `platforma_agv.jpg` — widok ogólny platformy AGV z kołami Mecanum (Rozdział 3, `rozdzial3_wymagania.tex`)
- `elektronika_esp32.jpg` — zbliżenie na płytkę ESP32-S3-DevKitC-1 i sterowniki BLDC (Rozdział 5, `rozdzial5_implementacja.tex`)
- `aplikacja_pc.png` — zrzut okna aplikacji `agv_joystick.py` z aktywnym `LINK: ONLINE` (Rozdział 5, `rozdzial5_implementacja.tex`)
- `stanowisko_testowe.jpg` — robot na linii bazowej stanowiska pomiarowego (Rozdział 6, `rozdzial6_testy.tex`)

## Wykresy wektorowe PDF (generowane przez `pc_app/analyze_logs.py`)
- `wykres_pid_predkosc.pdf` — odpowiedź skokowa prędkości kół dla porównywanych wariantów nastaw PID (Rozdział 6.2)
- `wykres_cztery_kola.pdf` — synchronizacja prędkości wszystkich 4 kół LP, LT, PP, PT i zmiana kierunku (Rozdział 6.2)
- `wykres_yaw_pid.pdf` — dryft kursu `theta(t)` podczas jazdy na wprost: Yaw PID OFF vs ON (Rozdział 6.3)
- `wykres_trajektorie_xy.pdf` — trajektorie odometryczne `(X, Y)` dla jazdy na wprost, bokiem i po skosie 45° (Rozdział 6.3)
- `wykres_opoznienia_udp.pdf` — rozkład odstępów czasu `dt` między ramkami telemetrii UDP (Rozdział 6.4)
