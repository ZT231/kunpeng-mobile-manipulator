# 一次性：在鲲鹏板上执行命令并回传输出（用完即删，不留在板上）
# 用法: python kp_exec.py <本地cmd文件> [超时秒]
import io
import sys
import paramiko

HOST = "10.182.218.100"
USER = "root"
PWD = "openEuler"

cmd_path = sys.argv[1]
timeout = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0

with io.open(cmd_path, "r", encoding="utf-8") as f:
    cmd = f.read()

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(HOST, 22, USER, PWD, timeout=10, banner_timeout=20, auth_timeout=20)
si, so, se = c.exec_command(cmd, timeout=timeout)
out = so.read().decode("utf-8", "replace")
err = se.read().decode("utf-8", "replace")
rc = so.channel.recv_exit_status()
c.close()
print(out)
if err.strip():
    print("--- STDERR ---")
    print(err)
print("--- RC=%d ---" % rc)
