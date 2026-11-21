# Xue's car trigger diagnostic (11-19, ~17:15-17:20; flash s011 t02-t06; t01 = accidental start, no readings, per Xue)
Readings: Xue's xlsx -> xue_diag_readings.csv. Flash NOT erased (all old sessions also in the dump; all size_match True).
Note: the return zip's readings.csv / progress_log.md are the old 11-19 afternoon copies; the diag readings came as xlsx.
- r = (d0 + a) / encoder total: 1.013, 95 % CI [1.008, 1.019] (J's car with measured d0: 1.000). Xue's car moves ~1.3 %
  further than its encoder count x 0.2806 mm says.
- Bumper past the tape edge at the first SLOWING row: 23.8 mm [23.2, 24.4] with r; 20.8 with r = 1.
  J's car 29.3 [28.3, 30.3]. So Xue's car confirms the line ~5 mm EARLIER than J's, not later.
- Correction to RESULTS_J_side.md of the afternoon block: the "~12 mm later trigger" inferred there from hand minus encoder
  is not supported; most of that gap is explained by the encoder scale (r) and the firmware's trigger reference, not by a
  late trigger.
