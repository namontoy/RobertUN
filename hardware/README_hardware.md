# Hardware de RobertUN

Diseños de las placas de circuito impreso del rover, hechos en KiCad 9.

| Carpeta | Placa | Capas | Estado |
| --- | --- | --- | --- |
| `PDB_v2/` | Placa de distribución de potencia (PDB), versión 2.2 | 4 | **Vigente.** En fabricación |
| `WheelModule/` | Placa de control del módulo de rueda (una por rueda, seis en total) | 2 | **Vigente.** En fabricación |
| `BoardRover2/` | Versión anterior | — | **Obsoleta.** Se conserva como referencia; no fabricar |

## Notas

- Las seis ruedas usan la misma placa `WheelModule`. Las dos ruedas centrales no giran, así que no llevan el motor de dirección (NEMA 17) ni su driver.
- Las placas vigentes se comunican por el bus CAN del rover (250 kbit/s) y se alimentan desde la PDB.
- Algunos modelos 3D apuntan a rutas locales. La vista 3D puede salir incompleta, pero la fabricación no se afecta.

Proyecto 63611, Universidad Nacional de Colombia, Sede Medellín.
