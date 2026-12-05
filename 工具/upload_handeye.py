# -*- coding: utf-8 -*-
"""把 handeye_collect.py 上传到鲲鹏板 /root/kunpeng_vision/。

用法：python upload_handeye.py <板IP>
板 IP 用同目录 find_kunpeng.ps1 查（连手机热点时是 DHCP，地址会变）。
"""
import sys
import paramiko

SRC = r"D:\简历\STM32项目\4.ESP32-S3项目\RoboticArm_Kunpeng\kunpeng\robot\handeye_collect.py"
DST = "/root/kunpeng_vision/handeye_collect.py"


def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else "10.182.218.100"
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(ip, username="root", password="openEuler")
    s = c.open_sftp()
    s.put(SRC, DST)
    s.close()
    c.close()
    print("uploaded -> %s:%s" % (ip, DST))


if __name__ == "__main__":
    main()
