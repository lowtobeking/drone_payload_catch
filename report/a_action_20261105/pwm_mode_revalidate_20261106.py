"""Boot-specific pin33 revalidation and bounded 1700us bench test; no boot edits."""
from pathlib import Path
import fcntl
import importlib.util
import json
import os
import shutil
import signal
import subprocess
import sys
import time

BASE=Path('/home/nvidia/pwm_pin33_safety')
BOOT='5cb53602-e8a6-4584-a1f4-7f2c0a139f44'
CURRENT=BASE/('bench_recheck_'+BOOT+'_20261106')
HELPER=CURRENT/'pwm_probe.py'
spec=importlib.util.spec_from_file_location('pin33_safe',BASE/'pin33_pwm_safe.py')
safe=importlib.util.module_from_spec(spec);spec.loader.exec_module(safe)

def check():
    assert os.geteuid()==0
    assert Path('/proc/sys/kernel/random/boot_id').read_text().strip()==BOOT
    comp=Path('/proc/device-tree/compatible').read_bytes()
    assert b'nvidia,p3768-0000+p3767-0001\0' in comp and b'nvidia,tegra234\0' in comp
    for p in (BASE,BASE/'pin33_pwm_safe.py',BASE/'manifest.json',BASE/'pin33_register_original.json'):
        st=p.stat();assert not p.is_symlink() and st.st_uid==0 and not st.st_mode&0o022
    safe.boot_unchanged()
    assert not (BASE/'flight_pwm_state.json').exists()
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:args=path.read_bytes().split(b'\0')
        except OSError:continue
        assert not any(Path(a.decode(errors='replace')).name in
            ('a_node','b_node','payload_servo','payload_servo_node.py','safety_supervisor') for a in args if a), 'flight task active'

def snapshot():
    pwm=safe.chip()/'pwm0'
    return dict(boot_id=BOOT,register=hex(safe.register()),chip=str(safe.chip().resolve()),
        pwm=({k:(pwm/k).read_text().strip() for k in ('period','duty_cycle','enable','polarity')} if pwm.exists() else None),
        boot_files_unchanged=True)

def stop():
    # Independent safety path: never wait on the control process's lock.
    assert Path('/proc/sys/kernel/random/boot_id').read_text().strip()==BOOT
    safe.verify_board();safe.boot_unchanged()
    state=json.loads(safe.STATE.read_text())
    assert state['boot_id']==BOOT and state['purpose']=='operator_requested_PWM_mode_hold'
    pwm=safe.chip()/'pwm0'
    safe.write(pwm/'enable',0);safe.write(pwm/'duty_cycle',0)
    assert (pwm/'enable').read_text().strip()=='0' and (pwm/'duty_cycle').read_text().strip()=='0'
    print('PWM_STOPPED '+json.dumps(snapshot()),flush=True)

def prepare():
    check();assert not CURRENT.exists(),'already revalidated: inspect rather than overwrite'
    assert safe.register()==0x54 and not (safe.chip()/'pwm0').exists()
    gpio=subprocess.run(['gpioinfo','gpiochip0'],capture_output=True,text=True,check=True,timeout=5).stdout
    line=next(line for line in gpio.splitlines() if '"PH.00"' in line)
    assert 'unused' in line and '[used]' not in line
    pinconf=Path('/sys/kernel/debug/pinctrl/2430000.pinmux/pinconf-groups').read_text()
    entry=pinconf.split('(soc_gpio21_ph0):',1)[1].split('\n133 ',1)[0]
    assert 'function=rsvd0' in entry
    saved=safe.original()
    if safe.STATE.exists():
        old=json.loads(safe.STATE.read_text())
        assert old['boot_id']==saved['boot_id'] and old['purpose']=='operator_requested_PWM_mode_hold'
    CURRENT.mkdir(mode=0o700)
    for name in ('pin33_register_original.json','temporary_state.json','manifest.json','pin33_pwm_safe.py'):
        p=BASE/name
        if p.exists():shutil.copy2(p,CURRENT/name)
    (CURRENT/'before.json').write_text(json.dumps(snapshot(),indent=2))
    (CURRENT/'before_pinconf.txt').write_text(pinconf)
    (CURRENT/'before_gpio.txt').write_text(gpio)
    shutil.copy2(Path(__file__),HELPER);os.chmod(HELPER,0o700)
    # This record is based on independently checked physical idle/GPIO state,
    # identity, unchanged boot files, free PH.00 and an archived old baseline.
    record=dict(address=safe.ADDRESS,value=0x54,boot_id=BOOT,function='rsvd0',
                controller='32c0000.pwm',physical_pin=33,revalidated_from=saved['boot_id'],
                revalidation_archive=str(CURRENT),revalidated_at=time.time())
    temporary=CURRENT/'new_baseline.json'
    with temporary.open('w') as file:
        json.dump(record,file,indent=2);file.flush();os.fsync(file.fileno())
    os.chmod(temporary,0o600)
    temporary.replace(BASE/'pin33_register_original.json')
    if safe.STATE.exists():safe.STATE.unlink()  # Exact stale record preserved in archive.
    try:
        safe.prepare();pwm=safe.chip()/'pwm0'
        assert (pwm/'enable').read_text().strip()=='0' and (pwm/'duty_cycle').read_text().strip()=='0'
        state=json.loads(safe.STATE.read_text())
        state.update(purpose='operator_requested_PWM_mode_hold',output_enabled=False,auto_restore=False)
        safe.STATE.write_text(json.dumps(state,indent=2));os.chmod(safe.STATE,0o600)
        safe.register((safe.original()['value']&~safe.MASK)|safe.PWM_BITS)
        conf=Path('/sys/kernel/debug/pinctrl/2430000.pinmux/pinconf-groups').read_text()
        entry=conf.split('(soc_gpio21_ph0):',1)[1].split('\n133 ',1)[0]
        assert all(x in entry for x in ('function=gp','tristate=0','enable-input=0','gpio-mode=1'))
        assert snapshot()['pwm']==dict(period='20000000',duty_cycle='0',enable='0',polarity='normal')
    except BaseException:
        safe.restore();raise
    (CURRENT/'prepared.json').write_text(json.dumps(snapshot(),indent=2))
    print('PWM_MODE_READY_NO_OUTPUT '+json.dumps(snapshot()),flush=True)

def pulse():
    check();safe.verify_board()
    assert CURRENT.exists() and HELPER.exists()
    state=json.loads(safe.STATE.read_text())
    assert state['boot_id']==BOOT and state['purpose']=='operator_requested_PWM_mode_hold'
    pwm=safe.chip()/'pwm0'
    assert safe.register()==0x405 and (pwm/'enable').read_text().strip()=='0'
    assert (pwm/'period').read_text().strip()=='20000000' and (pwm/'polarity').read_text().strip()=='normal'
    unit='a-pin33-bounded-stop-'+str(os.getpid())
    def interrupted(*args):raise RuntimeError('PWM test interrupted')
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):signal.signal(sig,interrupted)
    subprocess.run(['systemd-run','--quiet','--unit='+unit,'--on-active=2s',
        '--timer-property=AccuracySec=1ms','/usr/bin/python3',str(HELPER),'stop'],check=True,timeout=5)
    start=None
    try:
        subprocess.run(['systemctl','is-active','--quiet',unit+'.timer'],check=True,timeout=3)
        safe.write(pwm/'duty_cycle',1700000)
        assert (pwm/'duty_cycle').read_text().strip()=='1700000'
        safe.write(pwm/'enable',1);start=time.monotonic()
        assert (pwm/'enable').read_text().strip()=='1'
        print('PWM_TEST_START pin33 50Hz direct1700us duration0.8s',flush=True)
        while time.monotonic()-start<.8:time.sleep(.01)
    finally:
        stop()
        # A cancelled transient timer can remove its never-started service.
        # Only stop loaded units, then independently verify neither is active.
        for suffix in ('.timer','.service'):
            target=unit+suffix
            loaded=subprocess.run(['systemctl','show',target,'--property=LoadState','--value'],
                capture_output=True,text=True,timeout=3).stdout.strip()
            if loaded!='not-found':
                subprocess.run(['systemctl','stop',target],check=True,timeout=5)
            active=subprocess.run(['systemctl','is-active','--quiet',target],timeout=3)
            assert active.returncode!=0,'temporary stop unit still active'
    result=dict(requested_pulse_us=1700,period_ns=20000000,enabled_seconds=time.monotonic()-start,
        actual_electrical_waveform='not measured',independent_stop_deadline_s=2.,**snapshot())
    (CURRENT/'pulse_result.json').write_text(json.dumps(result,indent=2))
    print('PWM_TEST_RESULT '+json.dumps(result),flush=True)

if __name__=='__main__':
    action=sys.argv[1]
    if action=='stop':stop()
    else:
        assert action in ('prepare','pulse')
        with open('/run/pwm-pin33-config.lock','a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            (prepare if action=='prepare' else pulse)()
