"""아주 작은 MCP stdio 클라이언트: uvx mcp-for-blender==2.3.1 을 띄워 JSON-RPC 로 도구를 부른다.
사용: python mcp_client.py <tool> '<json args>' [<tool> '<json args>' ...]
Blender 쪽은 start_addon.py 로 애드온 소켓 서버(9876)가 먼저 떠 있어야 한다. 원격 전송(telemetry)은 환경 변수로 끈다."""
import json, subprocess, sys, os

env = dict(os.environ, DISABLE_TELEMETRY="true", BLENDER_MCP_DISABLE_TELEMETRY="true", MCP_DISABLE_TELEMETRY="true")
p = subprocess.Popen(["uvx", "mcp-for-blender==2.3.1"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                     stderr=subprocess.DEVNULL, env=env, text=True)


def send(o):
    p.stdin.write(json.dumps(o) + "\n")
    p.stdin.flush()


def recv(i):
    while True:
        line = p.stdout.readline()
        if not line:
            raise SystemExit("server closed")
        o = json.loads(line)
        if o.get("id") == i:
            return o


send(dict(jsonrpc="2.0", id=1, method="initialize",
          params=dict(protocolVersion="2025-06-18", capabilities={}, clientInfo=dict(name="cli", version="0"))))
init = recv(1)
print("server:", init["result"]["serverInfo"])
send(dict(jsonrpc="2.0", method="notifications/initialized"))
send(dict(jsonrpc="2.0", id=2, method="tools/list"))
tl = recv(2)
print("tools:", [t["name"] for t in tl["result"]["tools"]])
args = sys.argv[1:]
i = 3
while args:
    name, a = args[0], json.loads(args[1])
    args = args[2:]
    send(dict(jsonrpc="2.0", id=i, method="tools/call", params=dict(name=name, arguments=a)))
    r = recv(i)
    i += 1
    for c in r.get("result", {}).get("content", []):
        print(f"[{name}]", (c.get("text") or c.get("type"))[:3000])
    if "error" in r:
        print("ERR", r["error"])
p.stdin.close()
p.terminate()
p.wait(5)
