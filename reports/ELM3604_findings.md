# ELM3604 sample failures after the half-cycle send fix

Across **21 recordings and 3,786,185 controller reads**, the driver marked **667,386 reads invalid (17.6269%)**. A continuous Wednesday outage accounted for **667,034** of them. The other **352** were two 176 ms voltage-clipping episodes on Tuesday evening. Friday had **0 invalid reads in 2,150,255 cycles**, including all seven reads matched to a late host send.

There were **0 repeated positive ELM timestamps, 0 timestamp-confirmed unseen slots in 3,119,131 clock-resolved slots, 0 skipped inferred host ticks, and 0 recorder queue drops**. Wednesday establishes 667,034 reads without a usable measurement. Its zero sample clock leaves the number of internal ADC conversions unresolved.

## Scope and rates

The host fix targeted scheduled tick + 0.5 ms from Tuesday, December 8, 2026 at **14:54:06 Vancouver time (21:54:06 UTC)**. The ELM alignment commit at **16:19:17 Vancouver time (23:19:17 UTC)** changed the ELM's 20 µs SYNC1 interval to zero on the 1 ms grid. These commit times define the scope. The bags establish observed timing and age, and lack deployed revision and launch shift metadata. The available captures represent about 63 minutes of recorded time on Tuesday, Wednesday and Friday. [Host phase fix](https://github.com/EzraKlukas/riser-control/commit/1ca699dce7b994d7887761aa991e93fe00d09c3e) · [ELM alignment fix](https://github.com/EzraKlukas/riser-control/commit/a6e15419f09b8dab31e64d7f790826a38d3253bc)

| Available captures | Controller reads | Invalid reads | Invalid rate | Timestamp-confirmed unseen slots |
| --- | ---: | ---: | ---: | ---: |
| After the host send fix | 3,786,185 | 667,386 | 17.6269% | 0 / 3,119,131 |
| After both Tuesday fixes | 3,711,780 | 667,386 | 17.9802% | 0 / 3,044,735 |
| Wednesday and Friday only | 2,817,289 | 667,034 | 23.6764% | 0 / 2,150,247 |
| Excluding Wednesday's continuous outage | 3,119,151 | 352 | 0.01129% | 0 / 3,119,131 |
| Friday only | 2,150,255 | 0 | 0% | 0 / 2,150,247 |

The logs list **206,471 cycles** for Tuesday's **ethercat_20261208T170936**, with zero queue drops. That bag is absent locally and is excluded from all rates. Activity between captures is unobserved. The log for this bag and the Tuesday deactivation below is ~/.ros/log/ros2_control_node_43965_1796774916070.log.

## All three episodes

| Vancouver start | Capture and cycles | What the read saw |
| --- | --- | --- |
| Tuesday 17:37:06.586 | 20261208T173537, 88,729–88,904 | 176 invalid reads. X1 showed General Error for 88 reads and X3 for 176. Both hit the positive conversion limit. |
| Tuesday 17:38:52.298 | 20261208T173537, 194,441–194,616 | 176 invalid reads with the same X1 and X3 error counts and clipping. |
| Wednesday 18:26:11.090 | 20261209T182611, 1–667,034 | 667,034 invalid reads over 667.033 s. Every channel reported zero valid samples and TxPDO invalid. The sample clock stayed zero. |

### Tuesday voltage excursions and the red-to-green transition

The two bursts are **consistent with the reported hardware zeroing**. They repeated 105.712 s apart. In each, the reconstructed inputs on X1 (Mx) and X3 (Fy) reached **+10.73742 V**, the expected positive endpoint for the configured extended-range conversion. X1 was at that endpoint for 87 reads per burst and X3 for 175. X2 (Fz) peaked at 9.60 V and 9.08 V respectively, with no General Error. Onset error appeared one tick before the rail value in both bursts. The input estimate comes from inverting the three populated columns of the factory matrix and multiplying by the configured gain × excitation. [ELM scaling and channel mapping](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/elm3604.hpp#L17-L76) · [Factory calibration and amplifier settings](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_bringup/config/force_plate_wrench_calibration.yaml#L45-L70) · [Beckhoff voltage ranges](https://infosys.beckhoff.com/content/1033/elm3xxx/9784213771.html)

WKC was complete (1 for this ELM domain), the terminal was operational, all three counter deltas remained 1, and 0x6005 advanced exactly 1 ms. The host phases of the matched sends were **500.612–501.850 µs**. Sample age at the DC frame latch was **248.797–252.987 µs**. The driver checks all wired channels and rejects a range or General Error through mask 0x2700. Beckhoff's channel OK LED turns red for faults including measurement-range error and ADC saturation. X1 recovered first. On the first row after X3 came off the rail, the plate was valid again. A hardware autozero transient that overdrives the inputs during the operation and then returns them to range explains the observed red-to-green behavior. The bags captured the electrical signature. The exact zero action and LED transitions were unrecorded. Green establishes a valid input, while the post-recovery voltages were still several volts from zero. [Driver validity gate](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/elm3604.hpp#L99-L151) · [Beckhoff PAI status](https://infosys.beckhoff.com/content/1033/elm3xxx/3360562059.html) · [Beckhoff channel LEDs](https://infosys.beckhoff.com/content/1033/elm3xxx/3276155403.html)

ROS /ankle_wrench/tare averages and subtracts a wrench offset downstream of the validity gate. All **2,002** rows marked software tare/mass active were valid. Neither clipping episode overlapped that marker, including the adjacent cycles with a recorded update. At the first burst the wrench export went invalid and the manager logged deactivating ankle_wrench and inverted_pendulum about 66 µs after the initial invalid read. It logged reactivation after the second burst, explaining why wrench output remained absent while the ELM recovered. Tuesday's update returned an error on invalid input. Friday's later five-cycle holdover can conceal a brief dropout in the wrench output. These rates use raw plate validity. [ROS tare service](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_wrench_aggregation/src/wrench_aggregation_controller.cpp#L297-L321) · [Tuesday validity check](https://github.com/EzraKlukas/riser-control/blob/a6e1541/src/riser_wrench_aggregation/include/riser_wrench_aggregation/wrench_aggregation_logic.hpp#L217-L225) · [Tuesday update and offset](https://github.com/EzraKlukas/riser-control/blob/a6e1541/src/riser_wrench_aggregation/include/riser_wrench_aggregation/wrench_aggregation_logic.hpp#L263-L280) · [Friday holdover](https://github.com/EzraKlukas/riser-control/commit/82f0d863619feeb07fdc791ddf006bf01d10a21b)

### Wednesday terminal acquisition outage

The lower 14 bits of all three headers were **0x3000** throughout. The terminal reported zero valid samples, a diagnostic message available, and TxPDO invalid. General Error and range bits were clear. All three counter deltas remained 1 while the 0x6005 timestamp and recorded input values stayed zero. The ELM remained OP with complete WKC. Send phase was near target (median **500.675 µs**, maximum **506.398 µs**) with zero read errors and zero late sends. The local launch log shows the capture started about 203 s after activation. [Driver PDO sample and timestamp binding](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/elm3604.hpp#L54-L88) · [Beckhoff PAI status](https://infosys.beckhoff.com/content/1033/elm3xxx/3360562059.html)

The terminal was exchanging PDOs and issuing updated PDO counters, while its measurement path supplied no usable data. A startup synchronization problem or persistent terminal acquisition state fits the whole-run pattern better than occasional jitter. The bench documentation records the same OP/complete/zero-clock symptom and recovery after repowering with the same PDO and DC settings. Wednesday had no usable cyclic DC-register capture (result −38) or diagnostic history text. Missing SYNC pulses, a terminal fault with pulses present, and a persistent configuration/state issue remain distinct possibilities. [Bench zero-clock observation](https://github.com/EzraKlukas/riser-control/blob/8822cf4/src/riser_motion/README.md#capture-distributed-clocks) · [Beckhoff diagnosis history](https://infosys.beckhoff.com/content/1033/elm3xxx/4279305995.html)

### Host timing and the signature of a future phase crossing

The driver chooses the nearest scheduled tick and targets tick + 500 µs. The send-call timestamp measures host phase. The deadline bit reflects readiness and a 50 µs dispatch allowance. The **seven** Friday morning late sends all produced valid reads with a 1 ms ELM timestamp step. The largest host send phase was **642.265 µs**. All 352 short faults followed sends in the **500–505 µs** bin. Each capture starts with one receive whose transmitting row precedes the recording. [Send pacing and deadline logic](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/riser_system.cpp#L290-L323) · [Tick and receive order](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/riser_system.cpp#L1025-L1068) · [Capture phases and recorder sequence](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/cycle_profile.cpp#L221-L266)

Tuesday's healthy captures with DC registers had median ELM sample ages from **250 to 1,175 µs**, despite stable host send phase. The older age band can carry an earlier sample every cycle at a steady rate. Intermittently crossing the terminal's PDO update boundary would be expected to produce a repeated positive 0x6005 timestamp or a later jump greater than 1 ms with complete WKC. Neither pattern occurred. Wednesday and Friday lacked the frame-latched DC registers needed to measure absolute sample age. Friday still provided the advancing ELM timestamp. [DC age and phase methodology](https://github.com/EzraKlukas/riser-control/blob/8822cf4/src/riser_motion/README.md#capture-distributed-clocks)

Friday's healthy reads included **1,024,120** cycles with valid bottom-carriage feedback above 1 mm/s and **1,984,485** with a measured inverted-pendulum update. The two Tuesday clipping bursts occurred below that motion threshold. Wednesday was invalid both during its **73,604** moving cycles and throughout the rest of the capture. No recorded exported row marked CSV perturbation playback, multisine enabled, or button 4 held. Those exposures are therefore untested by these captures. The seven late sends were clustered within 80 ms. Their logged read-plus-update intervals were 4.5–38.6 µs, leaving most of the pre-send window available. The captured timing is consistent with a delay during send preparation or pacing, with the actual source of the delay unresolved.

## What to capture on the next occurrence

- **Zeroing test.** Time-stamp amplifier autozero and the separate ROS tare request. Record raw signed ADC values, the three PAI headers, and a channel LED time mark or CoE LED status. On an inhibited bench, reproduce a hardware zero while monitoring the amplifier output at an ELM input. This would distinguish a real voltage transient from internal ELM saturation or another conversion fault. Keep the steady offsets before and after the zero to measure its effect. [Beckhoff LED status](https://infosys.beckhoff.com/content/1033/elm3xxx/3276155403.html)
- **Zero-clock startup.** While the fault is present, save the 0x10F3 diagnostic messages and terminal/DC register results alongside 0x6005, OP, WKC, configured SYNC shifts and the loaded software revisions. Take a matching capture on the first successful start. CoE reads can be collected outside the real-time loop. [Current DC profile bindings](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/dc_profile.hpp#L35-L95) · [Beckhoff diagnosis history](https://infosys.beckhoff.com/content/1033/elm3xxx/4279305995.html)
- **Future timing miss.** Preserve send/receive sequence IDs, the scheduled tick, the host send-call phase, deadline bit, ELM DC latch and frame number, sample timestamp and headers. Keep some healthy reads on both sides. The repeated/jumped timestamp signature can then be compared with the specific frame that read it and with sample-age changes. [Driver capture bindings](https://github.com/EzraKlukas/riser-control/blob/6903144/src/riser_hardware/src/riser_system.cpp#L339-L367)

## Run the notebook on the laptop

Extract the ZIP and open **elm3604_post_fix.ipynb** in JupyterLab. The notebook uses the files beside it. Use **Run All Cells** to activate the episode picker and reproduce the charts. The inputs are ordinary CSV or gzip-compressed CSV. ROS and the original bags are only needed to regenerate the results.

~~~bash
python -m pip install jupyterlab "pandas>=2" matplotlib ipywidgets
python -m jupyterlab
~~~

| File | Contents |
| --- | --- |
| events.csv.gz | Every anomalous read, including each recorded cycle of Wednesday's outage. |
| context.csv.gz | Up to 12 neighboring captured reads on either side of each event, with event rows in events.csv.gz. Join by run and cycle. |
| episodes.csv | Inclusive cycle ranges and counts. An intervening healthy row or recorder hole breaks an episode. |
| runs.csv | Per-run coverage, full-run denominators, anomaly counts and timing percentiles. |
| conditions.csv | Overlapping operating exposures computed from all captured rows. Each condition has its own cycle denominator. |
| late_receives.csv | The seven reads matched to late sends, using the same fields as the event table. |

- **Identity and outcome.** run is the original Vancouver bag name minus the ethercat_ prefix. cycle is the per-capture sequence. utc_ns retains the exact integer ROS receive stamp and t_s is elapsed time from the first in-scope row. invalid is the captured negation of left_force_plate/valid. primary is a display label. Blank values indicate unavailable measurements.
- **Channel evidence.** chN_status stores the raw unsigned 16-bit header as decimal, chN_delta the modulo-4 delta, and chN_volts_est the reconstructed pre-tare terminal input. The low byte is valid sample count. Masks 0x0100, 0x0200, 0x0400, 0x1000 and 0x2000 mark General Error, underrange, overrange, diagnostic availability, and TxPDO invalid respectively. The validity gate leaves the diagnostic-only bit out of the reject mask.
- **Clock and loss.** elm_6005_ns is the exact terminal timestamp of channel 1. elm_step_us differences adjacent positive timestamps across consecutive recorder rows. A positive advance within ±50 µs of k × 1 ms contributes k resolved slots and k−1 unseen slots. Equal positive stamps are repeats. Unavailable or zero clocks and discontinuities are tracked separately. elm_age_us uses position-4 0x0910 minus 0x6005 when the diagnostic reply has WKC 1 and the sample stamp is positive. dc_frame associates the age measurement with the diagnostic frame.
- **Host and bus.** rx_send_phase_us, rx_read_and_update_us and rx_write_error_mask are from the send joined by rx_send_seq. tx_send_phase_us, tx_reference_phase_us, and tx_write_error_mask are from the current row. read_interval_us is host read-to-read time. The nominal tick advances are inferred from monotonic read time plus application-time offset. ELM WKC state 2 means complete. Decimal write-mask bit 32 marks a missed host send deadline.
- **Trial context.** tare_or_mass, wrench_valid, multisine and csv_playing require a completed wrench export. tare_or_mass_near includes the preceding and following consecutive recorder rows. button_4 is available in the newer bags. bottom_velocity_m_s requires valid motor feedback. pendulum_update_us is the controller manager's measured duration.

## Regenerate from the original bags

Run from the repository root. The projection step needs the ROS Jazzy Python modules, NumPy and PyYAML. The reduction step also needs pandas.

~~~bash
source /opt/ros/jazzy/setup.bash
python3 reports/elm3604_extract.py data /tmp/elm3604-projection
python3 reports/elm3604_reduce.py /tmp/elm3604-projection data/elm3604_post_fix
~~~
