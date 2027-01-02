"""Run temporary low-priority offline replay as radxa. No motor or service writes."""
from pathlib import Path
import base64, getpass, hashlib, json, secrets, paramiko

D=Path(__file__).resolve().parent
source=D.parent/"local/manual-board"
names="walk.so sit.so params.bin gains.bin frames.bin cases.json replay_board.py".split()
hashes={n:hashlib.sha256((source/n).read_bytes()).hexdigest() for n in names}
host="192.168.50.71"
client=paramiko.SSHClient()
key=paramiko.HostKeys(str(Path.home()/".ssh/known_hosts"))[host]["ssh-ed25519"]
assert base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip("=")=="SEt6klt6LXzglYwXELpsd04OYK03jzdM24DjLRzBc2s"
client.get_host_keys().add(host,"ssh-ed25519",key)
def run(cmd):
    _,out,err=client.exec_command(cmd,timeout=90)
    data=out.read().decode()
    warning=err.read().decode()
    if out.channel.recv_exit_status():raise RuntimeError(warning)
    return data.strip()

def check():
    r=json.loads(run("robotctl health --json"))
    service=next(s for s in r["software"]["services"] if s["name"]=="robotd")
    info=dict(revision=service["revision"],pid=run("systemctl show robotd -p MainPID --value"),
              loop=r["robot"]["control_loop"],healthy=r["robot"]["healthy"])
    print(info,flush=True)
    return info

with client:
    client.connect(host,username="radxa",password=getpass.getpass("SSH password: "),
                   look_for_keys=False,allow_agent=False,timeout=8)
    if run("hostname")!="duck-6376":raise RuntimeError("identity")
    before=check()
    if not before["healthy"]:raise RuntimeError("unhealthy")
    folder="manual-replay-"+secrets.token_hex(8)
    with client.open_sftp() as sftp:
        sftp.mkdir(folder,0o700)
        try:
            for name in names:sftp.put(str(source/name),folder+"/"+name)
            actual=run("cd "+folder+" && sha256sum "+" ".join(names))
            if {line.split()[1]:line.split()[0] for line in actual.splitlines()}!=hashes:
                raise RuntimeError("transfer mismatch")
            result=json.loads(run("cd "+folder+" && nice -n 15 python3 -I -B replay_board.py"))
            after=check()
            result.update(before=before,after=after,sha256=hashes)
            (D/"board_result.json").write_text(json.dumps(result,indent=2)+"\n")
            print(result["frames"],result["ms"],result["over20ms"],result["rows"])
        finally:
            for name in names:
                try:sftp.remove(folder+"/"+name)
                except FileNotFoundError:pass
            sftp.rmdir(folder)
