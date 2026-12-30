Original standalone capture test, headless by default.
Build: bash build.sh
Test: sudo bash run.sh --frames 10000 --timeout 100 --csv /home/keqi/new-frames.csv
CSV must not already exist.
Continuous: sudo bash run.sh
Stop: Ctrl+C
Original source from prior 1.61 test; hardware driver is not replaced.
Startup script accepts this host shanhai driver / poll_mode=1.
