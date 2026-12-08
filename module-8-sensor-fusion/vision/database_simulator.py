"""Generate the sample pharmacy patient/medicine database CSV.

Creates patients_medicines.csv in the same folder by default.
"""
from __future__ import annotations

import argparse
import csv
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT = os.path.join(HERE, "patients_medicines.csv")

FIELDS = [
    "patient_id",
    "first_name",
    "last_name",
    "dob",
    "medicine_name",
    "medicine_code",
    "sticker_color",
    "quantity",
]

ROWS = [
    {"patient_id": "1", "first_name": "John", "last_name": "Smith", "dob": "03-14-1985", "medicine_name": "Aspirin", "medicine_code": "12", "sticker_color": "red", "quantity": "1"},
    {"patient_id": "1", "first_name": "John", "last_name": "Smith", "dob": "03-14-1985", "medicine_name": "Ibuprofen", "medicine_code": "27", "sticker_color": "blue", "quantity": "2"},
    {"patient_id": "2", "first_name": "Mary", "last_name": "Jones", "dob": "07-22-1990", "medicine_name": "Metformin", "medicine_code": "34", "sticker_color": "green", "quantity": "1"},
    {"patient_id": "2", "first_name": "Mary", "last_name": "Jones", "dob": "07-22-1990", "medicine_name": "Lisinopril", "medicine_code": "45", "sticker_color": "yellow", "quantity": "1"},
    {"patient_id": "3", "first_name": "David", "last_name": "Lee", "dob": "11-05-1978", "medicine_name": "Amoxicillin", "medicine_code": "56", "sticker_color": "orange", "quantity": "2"},
    {"patient_id": "3", "first_name": "David", "last_name": "Lee", "dob": "11-05-1978", "medicine_name": "Atorvastatin", "medicine_code": "63", "sticker_color": "purple", "quantity": "1"},
    {"patient_id": "4", "first_name": "Sarah", "last_name": "Brown", "dob": "01-30-1995", "medicine_name": "Omeprazole", "medicine_code": "71", "sticker_color": "white", "quantity": "1"},
    {"patient_id": "4", "first_name": "Sarah", "last_name": "Brown", "dob": "01-30-1995", "medicine_name": "Losartan", "medicine_code": "82", "sticker_color": "black", "quantity": "2"},
    {"patient_id": "5", "first_name": "James", "last_name": "Wilson", "dob": "09-18-1982", "medicine_name": "Tylenol", "medicine_code": "89", "sticker_color": "pink", "quantity": "1"},
    {"patient_id": "5", "first_name": "James", "last_name": "Wilson", "dob": "09-18-1982", "medicine_name": "Cetirizine", "medicine_code": "94", "sticker_color": "cyan", "quantity": "1"},
]


def write_database(path: str = DEFAULT_OUT) -> str:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(ROWS)
    return path


def parse_args():
    parser = argparse.ArgumentParser(description="Generate patients_medicines.csv database.")
    parser.add_argument("--out", default=DEFAULT_OUT, help="Output CSV path")
    return parser.parse_args()


def main():
    args = parse_args()
    path = write_database(args.out)
    print(f"Wrote {len(ROWS)} rows to {path}")


if __name__ == "__main__":
    main()
