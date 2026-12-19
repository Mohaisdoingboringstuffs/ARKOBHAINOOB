.PHONY: test loopback sim sim-task2 sim-task3 sim-task4 sim-all fault bench preflight plot web clean

# offline unit tests (no hardware needed)
test:
	python3 -m unittest discover -s tests -v

# the mavlink code against a fake ArduSub
loopback:
	python3 tests/mavlink_loopback.py

# whole missions in the simulator
sim:
	python3 run_mission.py --sim
sim-task2:
	python3 run_task2.py --sim
sim-task3:
	python3 run_task3.py --sim
sim-task4:
	python3 run_task4.py --sim
sim-all:
	python3 run_all.py --sim

# fault injection: how the missions fail under currents / noise / comm drop-out
fault:
	python3 -m unittest tests.test_faults -v

# single-axis tuning on the real vehicle: make bench TEST=heading|depth
TEST=heading
bench:
	python3 tools/bench_test.py $(TEST)

# pre-dive checklist (add HW=1 for the bar30 + pixhawk + failsafe-param probes)
HW=
preflight:
	python3 tools/preflight.py$(if $(HW), --hardware,)

# tuning numbers from the newest telemetry csv
plot:
	python3 tools/plot_log.py --summary

# the web ground station in ur browser (password printed on start)
web:
	python3 ground_station/web_station.py

clean:
	rm -rf logs
	rm -rf auv/__pycache__ tests/__pycache__ tools/__pycache__ ground_station/__pycache__
