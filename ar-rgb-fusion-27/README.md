# RoomAI Fusion 26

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
GitHub Actions voert de native Rust-tests uit en bouwt WASM voor Fusion 26. Browser-/Android-sensorvalidatie moet nog op het toestel plaatsvinden.

## v23 wijzigingen
- TSDF-surfelpunten worden niet langer met een vaste lichtblauwe kleur over de RGB-overlay getekend. Ze hebben nog geen betrouwbare kleurassociatie.
- Occupancy-updates zijn conservatiever: hit +0.35, free −0.20; classificatie vereist log-odds ≥1.40 (bezet) of ≤−1.00 (vrij). Dit vertraagt de zekerheidsopbouw, maar is geen gekalibreerde kans en corrigeert geen gecorreleerde frames volledig.
- De bestaande RGB-puntenwolk wordt nog niet automatisch opgeschoond. Er is nog geen betrouwbare koppeling waarmee vrije-ruimtewaarnemingen oude punten veilig kunnen verwijderen.


## v26 — conservatieve verwijdering van verouderde punten
- De RGB-puntenwolk wordt per nieuwe diepte-opname opnieuw gecontroleerd vanuit de actuele XR-camera-pose.
- Een punt telt alleen als vrij-ruimte-tegenbewijs wanneer de dieptesensor op dezelfde projectie een aantoonbaar verder gelegen oppervlak ziet (minimaal 12 cm achter het bestaande punt). Een dichterbij gemeten oppervlak is occlusie en telt nadrukkelijk niet als bewijs om iets te verwijderen.
- Alleen na drie voldoende verplaatste kijkposities (minimaal 3,5 cm translatie of 5 graden rotatie tussen controles) wordt een punt verwijderd.
- De controle is begrensd tot circa 3.500 punten per opname om de AR-hoofdthread niet onnodig te belasten. Daardoor kan opruiming meerdere frames nodig hebben.
- Dit is een eerste conservatieve free-space cleanup, geen volledige dynamische objecttracking. Diepte-ruis, posefouten en beperkte kijkhoeken kunnen nog punten laten staan of incidenteel foutieve verwijdering veroorzaken. Test dit daarom eerst met een stilstaande kamer en beweeg rustig om een object heen.


## v26 — adaptieve ruimtelijke resolutie
- Drie niveaus: 4 cm voor waarnemingen verder dan 3 m, 2 cm tussen 1,5 en 3 m, en 1 cm dichterbij dan 1,5 m.
- Een fijnere opname vervangt een grover ouder punt in dezelfde bovenliggende cel. Een grovere opname overschrijft nooit al aanwezige fijnere punten.
- Elk punt krijgt een eigen fysieke renderdiameter die bij zijn resolutieniveau past; dichterbij gemeten details worden dus ook zichtbaar kleiner.
- Maximum verhoogd naar 60.000 punten. Dit blijft een beperkte hiërarchische voxelrepresentatie, geen echte octree of mesh; grensgevallen kunnen nog gaten of onregelmatige dichtheid geven.


## v26 — resolutiediagnostiek
- Toont de werkelijke aantallen opgeslagen 1 cm-, 2 cm- en 4 cm-punten.
- Vergroot de maximale geprojecteerde puntdiameter zodat fysieke puntgroottes minder snel door de renderer worden afgevlakt.
- Maakt expliciet dat perspectiefcorrectie ervoor kan zorgen dat grote verre en kleine nabije voxels op het scherm ongeveer even groot lijken.
- Dit is nog steeds een drie-niveau voxelmap en geen echte octree.


## v27 — worker-based RGB-D fusion
- CPU-intensive point reconstruction, voxel fusion and free-space cleanup run in a dedicated Web Worker rather than the XR render callback.
- Native WebXR depth and RGB buffers are copied during the active XR frame and transferred to the worker; the worker owns the accumulated point map and returns render snapshots.
- Four distance-based levels: 5 mm (<0.75 m), 1 cm (<1.5 m), 2 cm (<3 m), and 4 cm (farther away). 5 mm is a storage cell size, not a claim of 5 mm sensor accuracy.
- Processing is serialized: while the worker is busy, the next fusion sample is skipped rather than queued. ICP, pose graph and historical keyframe replay are not implemented yet.
