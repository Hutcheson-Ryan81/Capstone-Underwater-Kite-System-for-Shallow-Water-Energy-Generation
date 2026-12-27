# Underwater Kite System for Shallow-Water Energy Generation

Senior capstone project | The Ohio State University | Electrical and Computer Engineering

## Project overview

A five-person engineering team is developing a scaled underwater kite prototype for shallow-water energy generation. My role as team lead focuses on FPGA-based flight control, RTL verification, and system integration.

## Project documentation

| Resource | Description |
| --- | --- |
| [Personal Capstone Project Report](Ryan_Hutcheson_Capstone_Controls.pdf) | Summary of my technical contributions, control architecture, and verification results. |
| [Full Team Capstone Report](Team_Kite_Energy_Semester_Report.pdf) | Detailed team design documentation. |
| [Interactive Flight Simulator](https://hutcheson-ryan81.github.io/marine-kite-flight-simulator/) | Browser-based demonstration of trajectory tracking, telemetry, and fault behavior. |

## Preliminary FPGA verification

- 66 of 66 RTL functional checks passed.
- Cyclone IV E FPGA: 746 logic elements (0.65% utilization).
- Estimated maximum clock frequency: 130.02 MHz against a 100 MHz constraint.
- Positive setup and hold timing slack.

## Simulator source

- [`index.html`](index.html): browser interface.
- [`model.js`](model.js): simulation logic.

## Project status

The controller has undergone preliminary RTL verification and synthesis. The interactive simulator is illustrative; integrated prototype testing and measured power generation remain future work.
