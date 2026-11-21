2026-11-19 ~15:46 UTC, J car, before the scale/trigger diagnostic.
- 20261119_jcar_predump: dump timed out (60 s default too short for 889 KB); raw bytes only, INCOMPLETE.
- 20261119_jcar_predump_b: started while the first dump was still streaming; got only the tail (s043-s046), INCOMPLETE.
- 20261119_jcar_predump_c: clean full dump (--timeout 200); use this one.
Nothing erased. Kept all three per the raw-data rule.
- predump_c is missing s035 (start of the stream lost); s035 is already safe in 20261117_jcar_edgeangle_full (all size_match True).
