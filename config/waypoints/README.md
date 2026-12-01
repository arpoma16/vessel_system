# Waypoint GPS

Le missioni passano `waypoint_file:=/percorso/rotta.yaml` ai controller.
Usare un'origine uguale a `spherical_coordinates` del mondo Gazebo.
Latitudine e longitudine sono in gradi WGS84. I controller proiettano
i punti nei metri locali ENU, così i veicoli che navigano tramite
odometria possono seguire le stesse coordinate geografiche.

```yaml
origin: {latitude: 41.685703, longitude: -8.838577}
routes:
  nautilus:
    - {latitude: 41.685573, longitude: -8.838577}
  x500:
    - {latitude: 41.685653, longitude: -8.838782}
  uuv_bluerov2_heavy:
    - {latitude: 41.685541, longitude: -8.838577, depth: 2.5}
```

Per l'UUV, `depth` indica la profondità in metri, positiva verso il basso.
L'X500 usa la quota impostata dalla missione. Il rimorchiatore legge la
chiave `tug_boat`. La A36 pubblica un fix GPS per localizzazione.

## Due X500 nella stessa scena

I launch `viana_fleet.launch.py` e `windturbine_fleet.launch.py`
usano rispettivamente `viana_port.yaml` e `ocean_world.yaml`. I droni
`x500_1` e `x500_2` leggono le chiavi omonime sotto `routes`.
Entrambi partono dal ponte della A36, con quote di volo distinte.

Si può riutilizzare lo stesso file quando si avvia solo una parte della
flotta. Per esempio, con `spawn_x500_2:=false` la rotta `x500_2`
rimane nel file e non viene caricata. Se la rotta di un veicolo avviato
manca, il suo nodo di missione segnala il nome e il percorso del file.
