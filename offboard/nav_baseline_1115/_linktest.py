import socket, struct, time

s = socket.socket()
s.settimeout(10)
try:
    s.connect(("127.0.0.1", 18765))
    t0 = time.time()
    total = 0
    while time.time() - t0 < 8:
        data = s.recv(65536)
        if not data:
            print("EOF after", round(time.time() - t0, 2))
            break
        total += len(data)
        print("recv chunk", len(data), "total", total, "t", round(time.time() - t0, 2))
    print("TOTAL", total)
except Exception as e:
    print("TEST_ERR", repr(e))
s.close()
