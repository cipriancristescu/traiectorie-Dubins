# Proiect SPER: Traiectorie Dubins prin puncte intermediare

Tema implementeaza parcurgerea unei liste de puncte intermediare folosind segmente Dubins si alege ordinea punctelor cu o abordare de tip Traveling Salesman Problem.

## Ce este o traiectorie Dubins

O traiectorie Dubins este cel mai scurt drum intre doua configuratii plane `(x, y, heading)` pentru un robot/vehicul care merge doar inainte si are o raza minima de intoarcere. Drumul este format din trei primitive: arce de cerc si/sau segment drept.

## Primitivele Dubins

Exista sase combinatii posibile:

- `LSL`: stanga, drept, stanga
- `LSR`: stanga, drept, dreapta
- `RSL`: dreapta, drept, stanga
- `RSR`: dreapta, drept, dreapta
- `RLR`: dreapta, stanga, dreapta
- `LRL`: stanga, dreapta, stanga

Pentru fiecare pereche de waypoint-uri se calculeaza toate primitivele valide, apoi se alege cea cu lungimea minima.

## Influenta razei minime

Raza minima de intoarcere controleaza cat de strans poate vira robotul. O raza mica permite curbe mai stranse si de obicei traiectorii mai scurte. O raza mare forteaza arce mai largi, poate schimba primitiva optima si poate modifica inclusiv ordinea optima a punctelor.

## Partea de TSP

Pentru fiecare raza se construieste o matrice de distante Dubins intre toate perechile de puncte. Primul punct ramane start fix. Pentru maximum 8 puncte se foloseste brute force, adica se verifica toate permutarile posibile ale celorlalte puncte. Pentru liste mai mari exista si o metoda nearest neighbor, care alege mereu urmatorul punct cel mai apropiat.

## Structura proiectului

- `dubins_core.py`: formulele Dubins, waypoint-uri si calculul celui mai scurt segment
- `tsp_solver.py`: matricea de distante si metodele TSP
- `planner.py`: ordoneaza punctele si construieste traiectoria completa
- `visualization.py`: genereaza graficele
- `main.py`: exemplu complet de rulare
- `output/`: imaginile si fisierul CSV generate la rulare

## Rulare

Instalati dependintele necesare:

```bash
pip install numpy matplotlib
```

Rulati proiectul:

```bash
python main.py
```

Programul afiseaza in consola raza, ordinea punctelor, lungimea totala si primitivele Dubins folosite. Rezultatele sunt salvate in folderul `output/`:

- `traiectorie_raza_1.png`, `traiectorie_raza_2.png`, `traiectorie_raza_4.png`, `traiectorie_raza_6.png`: traiectoria finala pentru fiecare raza
- `comparatie_raze.png`: comparatie vizuala intre toate razele
- `lungime_vs_raza.png`: graficul lungimii totale in functie de raza minima
- `results_summary.csv`: tabel cu raza, metoda TSP, ordinea punctelor, lungimea totala, primitivele si lungimile segmentelor

## Cum se interpreteaza graficele

In graficele individuale, linia albastra reprezinta traiectoria Dubins completa, punctele marcate sunt waypoint-urile, iar sagetile portocalii indica heading-ul impus in fiecare punct. Eticheta `P3/vizita 1` inseamna ca punctul original cu indexul 3 este vizitat al doilea in traseul optim.

Figura `comparatie_raze.png` permite compararea formei traseului pentru raze diferite. Graficul `lungime_vs_raza.png` arata efectul razei minime asupra lungimii totale: pe masura ce raza creste, robotul vireaza mai larg, iar drumul devine in general mai lung.

## Ce se observa experimental

Cand raza minima creste, robotul nu mai poate lua viraje stranse, iar traiectoria devine mai ampla. Lungimea totala creste in general, iar segmentele de tip `RLR` sau `LRL` pot aparea mai des cand orientarea impusa la waypoint-uri cere intoarceri pronuntate. De asemenea, ordinea aleasa de TSP poate fi diferita pentru raze diferite, deoarece distanta Dubins depinde si de heading, nu doar de distanta euclidiana.

## Interpretarea rezultatelor obtinute

Problema rezolvata aici este un TSP cu start fix si drum deschis. Primul punct ramane punctul de plecare, dar robotul nu este obligat sa revina la start la final, deci nu se cauta un circuit inchis.

Pentru `R=1` si `R=2`, robotul poate vira relativ strans, asa ca ordinea optima ramane apropiata de ordinea geometrica naturala a punctelor. Pentru `R=4` si `R=6`, virajele devin mult mai largi. In aceste cazuri, distanta dintre doua puncte nu mai este dominata doar de apropierea lor in plan, ci si de orientarea de intrare si iesire. De aceea ordinea punctelor se schimba: TSP-ul alege perechi care produc o traiectorie Dubins mai scurta pentru raza respectiva.

Primitivele `LRL` si `RLR` apar mai ales la raze mari sau cand heading-urile impuse cer schimbari puternice de orientare pe distante relativ mici. Ele contin trei arce de cerc si pot deveni mai bune decat variantele cu segment drept atunci cand robotul trebuie sa se reorienteze mult, dar nu poate vira strans.

Fisierul `output/results_summary.csv` centralizeaza numeric rezultatele, iar graficul `output/lungime_vs_raza.png` arata evolutia lungimii totale in functie de raza minima.
