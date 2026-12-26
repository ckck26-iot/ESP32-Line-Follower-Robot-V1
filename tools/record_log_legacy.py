import socket
import datetime
import os

PORT = 47270
OUT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "log_chay_xe.csv")

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", PORT))
sock.settimeout(1.0)

print(f"=== HOP DEN GHI LOG XE 3 BANH (UDP :{PORT}) ===")
print(f"Dang luu du lieu vao: {OUT_FILE}")
print("Nhan Ctrl + C sau khi xe chay xong luot de dung ghi!\n")

count = 0
with open(OUT_FILE, "w", encoding="utf-8") as f:
    f.write("time_ms,s1,s2,s3,s4,s5,active,error,dFilt,corr,pwmL,pwmR,dist,turnDir,state\n")
    try:
        while True:
            try:
                data, addr = sock.recvfrom(1024)
                line = data.decode("utf-8", errors="ignore").strip()
                if line:
                    f.write(line + "\n")
                    f.flush()
                    count += 1
                    if count % 20 == 1:
                        print(f"[{count:4d} mau] {line}")
            except socket.timeout:
                pass
    except KeyboardInterrupt:
        print(f"\nDa dung ghi! Tong cong luu {count} mau vao {OUT_FILE}")
