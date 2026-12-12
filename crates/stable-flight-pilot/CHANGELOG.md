# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

The companion computer's one program (#847). It owns the flight controller's native link
(`--link`, UDP or serial) and hosts the MAVLink ground-station bridge on it as the `gcs` service,
with every option the `stable-flight-bridge` binary had. One service at a time, the active
source, sends the flight controller control (heartbeats, commands, arm, regime); params,
autotune, and diagnostics pass from any. For agents: `GET /status` and `GET /events?since=<seq>`
on the bridge's HTTP server, `--json` events on stdout (connected, lost, armed, mode, landed,
link failsafe, source), `--log` flight logs as the bridge wrote them, and a clean SIGTERM (exit 0,
flight log flushed, the vehicle left to its link failsafe; exit 1 when it can't start, 3 on a
second signal).
