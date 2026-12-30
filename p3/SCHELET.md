# SAII4.0 · P3 · FOB-3: apărarea perimetrului bazei

Documentul de citit este `CITESTE.md`. Acolo stau misiunea și pașii ei, ce este simulat și ce este
emulat, cum se rulează, eșecul de la mijlocul misiunii, decizia cu cele patru criterii, comparația cu
regula de referință și limitele cunoscute.

De unde se pornește:

```bash
./0_verifica.sh                 # mediul și pachetele
./1_mediu.sh                    # T1: simularea, Gazebo și RViz
./4_misiune.sh 2                # T2: două misiuni nominale, regula de referință
./5_esec_misiune.sh 2           # T2: eșecul de la mijlocul misiunii
./6_compara.sh tabel            # tabelul comparativ, din misiunile deja rulate
```

În kitul primit, fișierul acesta ținea instrucțiunile de pornire pentru student: cum se dezarhivează,
ce se copiază din P2, ce are voie și ce nu are voie să fie modificat. Și-au făcut treaba și nu mai
privesc pe cine citește lucrarea, așa că au fost înlocuite cu trimiterea de mai sus.
