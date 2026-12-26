# Tools / Công cụ ghi dữ liệu

Two original Python scripts recovered from earlier project uploads are retained here without algorithm changes:

| Script | Purpose |
| --- | --- |
| [record_log_legacy.py](record_log_legacy.py) | Original 15-column UDP logger |
| [record_log_archive_legacy.py](record_log_archive_legacy.py) | Later 15-column logger with timestamped backups |

Both listen on UDP port 47270 and use only Python standard-library modules. They are **legacy scripts**: their 15-column headers and 1024-byte receive buffers do not match the current firmware's 18-column multi-line packets. Do not use them unchanged for current firmware. A verified original 18-column logger has not yet been recovered. The original CSV files in experiments are independent recovered assets.

The historical script overwrites log_chay_xe.csv on each run; use a separate working directory to protect archived data. Neither script was executed during this upload.
