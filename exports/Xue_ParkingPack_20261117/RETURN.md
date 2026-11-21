# Returning the results to J

1. Make sure every block was dumped (`measurements\<date>_<car>_<block>\`, all `size_match` True in manifest.csv).
2. Create a folder `Xue_Return_YYYYMMDD` containing:
   - `measurements\` (all dump folders exactly as written, raw files untouched)
   - `readings.csv` (filled, one row per trial, failed trials included)
   - `progress_log.md` (filled) and `contributions_row.md` (filled one line)
   - `code_changes\`: a copy of each firmware folder you uploaded **as it was when uploaded**
     (with the BOX_INNER_LENGTH_MM value you used), named e.g. `ParkClosedLoop_JCar_box95\`
   - `media\`: photos (sensor spacing, set-up) and any videos
3. Zip it as `Xue_Return_YYYYMMDD.zip` and send it to J (Teams/OneDrive/email; if it is too big, put the
   videos in a separate link).
4. Do not delete anything on your laptop until J confirms he has received and unpacked it.

On J's side: `python tools\merge_xue_return.py <zip> --dest "D:\Bristol\Robotics Science & Systems (TB-1)\XueReturns"`
unpacks into `XueReturns\YYYYMMDD\` (never overwrites; adds a suffix if it exists) and prints a summary.
