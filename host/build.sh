#!/bin/sh
set -eu
umask 022
cd "$(dirname "$0")"
mkdir -p build
cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 ../firmware/staging.c staging_test.c -o build/staging-test
./build/staging-test
cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 -DAB_APP ../firmware/staging.c staging_test.c -o build/staging-test-ab
./build/staging-test-ab
cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 sensor_test.c -o build/sensor-test
./build/sensor-test
if [ -f ../build/ab/app-a.bin ] && [ -f ../build/ab/app-b.bin ]; then
    cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 ../boot/image_test.c -o build/image-test
    (cd .. && ./host/build/image-test)
    bash upgrade_test.sh
fi
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 test.cpp -o build/test
./build/test
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 link_test.cpp -o build/link-test
./build/link-test
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 stress_test.cpp -o build/stress-test
if ! ./build/stress-test > build/stress-test.log 2>&1; then
    cat build/stress-test.log >&2
    exit 1
fi
tail -n 1 build/stress-test.log
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 imu_test.cpp -o build/imu-test
./build/imu-test
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 can_recovery_test.cpp -o build/can-recovery-test
python3 - <<'PY'
import subprocess
with subprocess.Popen(['build/imu-test','--recovery'], stdin=subprocess.PIPE,
                      stdout=subprocess.PIPE, text=True) as proc:
    try:
        assert proc.wait(timeout=7)==0
    finally:
        if proc.poll() is None: proc.kill()
    lines=proc.stdout.read().splitlines()
events=[s.split(',')[0] for s in lines if s.startswith('IMU')]
assert events==['IMU_WAIT','IMU_VERIFY','IMU_VERIFY','IMU_WAIT',
                'IMU_VERIFY','IMU_VERIFY','IMU_RESUMED','IMU1K',
                'IMU_WAIT','IMU_VERIFY','IMU_VERIFY','IMU_RESUMED','IMU1K'],lines
assert [s.split(',')[1] for s in lines if s.startswith('IMU1K,')]==['1','5']
print('PASS startup, second outage before confirmation, wrap, freeze, transport failure')
with subprocess.Popen(['build/can-recovery-test'], stdin=subprocess.PIPE,
                      stdout=subprocess.PIPE, text=True) as proc:
    try:
        assert proc.wait(timeout=8)==0
    finally:
        if proc.poll() is None: proc.kill()
    rows=proc.stdout.read().splitlines()
events=[s.split(',')[0] for s in rows if s.startswith(('CAN_', 'IMU'))]
assert events==['CAN_RETRY','CAN_RETRY','CAN_WAIT','CAN_VERIFY','CAN_VERIFY',
                'CAN_RESUMED','IMU1K','CAN_RETRY','CAN_RETRY','CAN_VERIFY',
                'CAN_VERIFY','CAN_RESUMED','IMU'],rows
assert [s.split(',')[1] for s in rows if s.startswith('IMU')]==['3','8']
print('PASS CAN startup, stale fragment, repeat failure, version re-probe, read-only guard')
PY
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 package_test.cpp -o build/package-test
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 main.cpp -o build/can-probe.new -l:libusb-1.0.so.0
mv -f build/can-probe.new build/can-probe
