import socket


def send_param(ip, port, param):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.sendto(str(param).encode(), (ip, port))
    finally:
        sock.close()


if __name__ == "__main__":
    target_ip = "192.168.251.55"
    target_port = 12345
    param = "hello, world"
    send_param(target_ip, target_port, param)
    print("Sending completed.")
