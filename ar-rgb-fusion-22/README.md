# RoomAI Fusion 22

Nieuwe experimentele versie, zonder oudere versies te overschrijven.

## Wat is nieuw
- Sparse probabilistische occupancy-map in Rust/WASM naast de bestaande TSDF.
- Raycasting vanuit iedere geldige metrische dieptemeting: voxels vóór het meetoppervlak krijgen vrij-ruimte-evidence; het eindpunt krijgt bezettings-evidence.
- Log-odds worden begrensd en herhaalde metingen worden bijgehouden.
- Unknown blijft impliciet: een voxel die niet is waargenomen bestaat niet in de sparse map.
- Worker geeft aantallen vrije, bezette en onzekere voxels terug voor diagnose.

## Beperkingen
Dit is nog geen volledige seeded region-growing / connected-component filter, geen objectsegmentatie en geen adaptieve octree. De bestaande TSDF-surfacepunten zijn geen gesloten mesh. De map gebruikt momenteel een vaste 5 cm occupancy-resolutie en geen pose-graph/loop closure. Raycasts van aangrenzende pixels zijn gecorreleerde waarnemingen; confidence is daarom indicatief en geen gekalibreerde kans.

## Test
GitHub Actions voert de native Rust-tests uit en bouwt WASM voor Fusion 22. Browser-/Android-sensorvalidatie moet nog op het toestel plaatsvinden.
