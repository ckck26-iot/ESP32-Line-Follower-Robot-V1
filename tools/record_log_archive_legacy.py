import socket
import datetime
import os
import shutil

PORT = 47270
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_FILE = os.path.join(BASE_DIR, "log_chay_xe.csv")
LOGS_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOGS_DIR, exist_ok=True)

# Sao lưu file log_chay_xe.csv cũ (nếu có) trước khi ghi lượt mới để không bao giờ mất dữ liệu thực nghiệm!
if os.path.exists(OUT_FILE) and os.path.getsize(OUT_FILE) > 100:
    mtime = datetime.datetime.fromtimestamp(os.path.getmtime(OUT_FILE))
    prev_backup = os.path.join(LOGS_DIR, f"log_{mtime.strftime('%Y%m%d_%H%M%S')}.csv")
    if not os.path.exists(prev_backup):
        shutil.copy2(OUT_FILE, prev_backup)

run_stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
HIST_FILE = os.path.join(LOGS_DIR, f"log_{run_stamp}.csv")

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", PORT))
sock.settimeout(1.0)

HEADER = "time_ms,s1,s2,s3,s4,s5,active,error,dFilt,corr,pwmL,pwmR,dist,turnDir,state\n"

print(f"=== HOP DEN GHI LOG XE 3 BANH (UDP :{PORT}) ===")
print(f"Dang luu truc tiep vao : {OUT_FILE}")
print(f"Ban sao lich su luot nay: {HIST_FILE}")
print("Nhan Ctrl + C sau khi xe chay xong luot de dung ghi!\n")

count = 0
with open(OUT_FILE, "w", encoding="utf-8") as f_latest, open(HIST_FILE, "w", encoding="utf-8") as f_hist:
    f_latest.write(HEADER)
    f_hist.write(HEADER)
    try:
        while True:
            try:
                data, addr = sock.recvfrom(1024)
                line = data.decode("utf-8", errors="ignore").strip()
                if line:
                    row = line + "\n"
                    f_latest.write(row)
                    f_latest.flush()
                    f_hist.write(row)
                    f_hist.flush()
                    count += 1
                    if count % 20 == 1:
                        print(f"[{count:4d} mau] {line}")
            except socket.timeout:
                pass
    except KeyboardInterrupt:
        print(f"\nDa dung ghi! Tong cong luu {count} mau vao:")
        print(f"  1) {OUT_FILE}")
        print(f"  2) {HIST_FILE}")
