# Production KPI tracker

The planner records submitted orders, phone variants, station operations, and station state changes in a local SQLite database. The database is persistent across planner and browser restarts.

By default, the database is stored at `~/.local/share/flextrix/production.sqlite3`. Set `FLEXTRIX_KPI_DB` to choose another file. The planner also starts a read-only HTTP API on `127.0.0.1:9010`; set `FLEXTRIX_KPI_PORT` to change the port.

The web GUI's **Production KPIs** tab reads these endpoints:

- `GET /api/production/summary` — aggregate order, phone, and operation metrics.
- `GET /api/production/orders` — order timestamps, phone records, and timestamped station-operation history.
- `GET /api/production/stations` — station cycle time, operation counts, and estimated OEE components.

Lead time is measured from planner order receipt to successful production completion. Success rate is completed orders divided by terminal (completed or failed) orders. Makespan is the elapsed span from the earliest submitted terminal order to the latest terminal completion in the recorded history. Operation cycle time is measured between station action request and result.

Station OEE is an observed estimate: availability is time reported `IDLE` or `BUSY` divided by observed station time; performance is ideal cycle time multiplied by completed operations divided by observed `BUSY` time (capped at 100%); quality is completed operations divided by completed plus failed operations. State telemetry older than five seconds is treated as offline. Missing inputs are shown as unavailable rather than as zero. No shift calendar or planned downtime schedule is available in the current ROS messages, so OEE should be interpreted as a telemetry-based estimate, not a shift-certified figure.

The tracker uses Python's built-in `sqlite3` and HTTP server modules; no additional runtime packages are required.
