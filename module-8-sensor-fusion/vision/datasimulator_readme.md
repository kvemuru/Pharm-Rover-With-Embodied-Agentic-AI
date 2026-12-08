# Database Simulator — `database_simulator.py`

## Purpose

`database_simulator.py` generates the sample pharmacy database CSV used by `medicine_status.py`. It writes a deterministic dataset of 5 patients with 2 medicines each.

## Output

- Default output: `vision/patients_medicines.csv` (same folder as the script)
- Format: CSV with header

### Columns

| Column | Description |
|---|---|
| `patient_id` | Patient serial number (`1`-`5`) |
| `first_name` | Patient first name |
| `last_name` | Patient last name |
| `dob` | Date of birth in `MM-DD-YYYY` format |
| `medicine_name` | Prescribed medicine name |
| `medicine_code` | Unique 2-digit medicine code (kept in DB; not used for visual search) |
| `sticker_color` | Circular sticker color used by robot vision |
| `quantity` | Prescribed quantity |

## How It Works

1. **Defines schema and data**
   - `FIELDS` lists the CSV column order.
   - `ROWS` contains 10 hardcoded records (5 patients × 2 medicines).

2. **Writes CSV (`write_database`)**
   - Creates output directory if needed.
   - Opens the output file in write mode (`utf-8`, newline-safe for CSV).
   - Uses `csv.DictWriter` to write the header and all rows.

3. **CLI interface (`parse_args`/`main`)**
   - `--out` optionally specifies output path.
   - Calls `write_database()` and prints row count and output path.

## Usage

```bash
# Generate default file: vision/patients_medicines.csv
python3 /workspace/vision/database_simulator.py

# Generate to a custom location
python3 /workspace/vision/database_simulator.py --out /workspace/vision/patients_medicines.csv
```

## Notes

- Running the script overwrites the output CSV.
- The data is intentionally fixed for reproducible demos/tests.
- To change patients or medicines, edit the `ROWS` list in `database_simulator.py`.
