# Testy Akceptacyjne

Testy akceptacyjne polegają na wykonaniu prostych misji przez fizycznego drona w sali 134. Dowodem zaliczenia każdego testu jest załączony materiał wideo.

## Zasady ogólne

Wszystkie testy mają być zrealizowane przy użyciu fizycznego drona w sali 134. Aby test został uznany jako ważny poniższe warunki muszą zostać spełnione:
* Operator po uruchomieniu skryptu misji w żaden sposób nie ingeruje w lot drona.
* Operator zachowuje ciągłą możliwość awaryjnego wyłączenia drona w przypadku zagrożenia kolizji ze ścianą, sufitem, innymi obiektami lub ludźmi.
* Test został przeprowadzony 3 razy w niezmiennej konfiguracji kodu i wszystkie próby kończą się powodzeniem

---

### Misja 1: Lot po wyznaczonych punktach
* **Cel:** Weryfikacja pozycjonowania.
* **Konfiguracja:** Trasa składa się z minimum 4 punktów pośrednich nieleżących na jednej prostej. Minimalna odległość między kolejnymi punktami wynosi 1,5m. Bezpieczny korytarz lotu zakłada utrzymanie minimum 1m odległości od przeszkód takich jak ściany, sufity czy meble.
* **Przebieg:** Dron znajduje się na wyznaczonym punkcie startowy. Skrypt wczytuje współrzędne i wznosi drona na wysokość 1m. Dron przelatuje przez wszystkie zadane punkty w zdefiniowanej kolejności. Na każdym punkcie dron zatrzymuje się w powietrzu i utrzymuje pozycję na minimum 1s. Po osiągnięciu ostatniego punktu dron utrymuje pozycję na 3s a następnie ląduje pionowo pod ostatnim punktem i wyłącza silniki.
* **Kryterium zaliczenia:** Dron odwiedza wyznaczone punkty i zatrzymuje się w miejscu w zadanej kolejności. Za odwiedzenie punktu uznaje się pozostanie w promieniu 0,25m od punktu. Za pozostanie drona w miejscu uznaje się dryf ze zmianą poycji nie większą niż 0,2m. Dron powinien wylądować w promieniu 0,3m od docelowego punktu lądowania (współrzędne poziome ostatniego punktu)
---

### Misja 2: Unikanie przeszkód z użyciem lidaru
* **Cel:** Weryfikacja czujnikiów odległości i reakcji drona w czasie rzeczywistym.
* **Konfiguracja:** Punkt startowy i docelowy znajdują się w odległości min. 4m od siebie. Na prostej między nimi umieszczona jest jedna, statyczna przeszkoda z nieprzezroczystego materiału. Przeszkoda ma mieć minimum 0,5m szerokości i gwarantować, że dron będzie zmuszony ją ominąć aby dotrzeć do celu. Dron w trakcie przelotu ma prędkość ograniczoną do max 0,8m/s
* **Przebieg:** Dron startuje i zaczyna autonomiczny lot po linii prostej w kierunku punktu docelowego. Na jego drodze stoi przeszkoda. Po wykryciu przeszkody w odległości mniejszej lub równej 1,5m algorytm przerywa standardowy lot i realizuje unikanie kolizji. Ominięcie polega na odchylenie trajektorii lotu drona w bok, ominięcie przeszkody z zachowaniem bezpiecznego marginesu minimum 0,3m po czym wraca na pierwotną oś trasy i dociera do punktu docelowego
* **Kryterium zaliczenia:** Brak kolizji, tj. dron nie dotyka przeszkody żadnym elementem konstrukcyjnym. Ponadto dron ma zachować minimum 0,3m dystansu między dronem a przeszkodą (mierzony od obrysu drona). Logi telemetrii drona mają pokazać, że zaszło wykrycie przeszkody i odpowiednia korekcja trajektorii celem ominięcia kolizji.

---

### Misja 3: Przeszukiwanie sali i detekcja markera z użyciem kamery
* **Cel:** Weryfikacja obrazu z kamery.
* **Konfiguracja:** Wyznaczona zostaje strefa przeszukania o wymiarach minimum 3x3m. W strefie umieszczony zostaje marker o maksymalnych wymiarach 0,2x0,2x0,2m. Marker może być w dowolnej pozycji ale poza bezpośrednim polem widzenia drona w momencie startu. Oświetlenie strefy ma być stałe i równomierne.
  * **Przebieg:** Dron startuje spoza strefy przeszukiwania lub z jej narożnika na stałą wysokość 1,5m. Skrypt realizuje przeszukiwania które pokryje 100% strefy. Z chwilą rozpoznania markera w kadrze kamery dron przerywa procedurę przeszukiwania i ląduje w promieniu do 0,25m od markera.
* **Kryterium zaliczenia:** Dron znajduje marker w czasie nieprzekraczającym 60s od startu misji. Ponadto dron ma nie przerwać przeszukiwania przed dotarciem do właściwego markera. W logach ma zostać zapisany znacznik czasu wykrycia markera.
