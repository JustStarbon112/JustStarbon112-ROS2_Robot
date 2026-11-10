# LabVIEW ROS 2 TCP receiver

`labview_ROS2.vi` is a TCP server on port `5000`; the ROS 2 node `labview_tcp_sender` is its client. The sender sends UTF-8 JSON records terminated with CRLF every 0.5 seconds. The payload intentionally matches the VI's two-field JSON cluster:

```json
{"target_station":"A","confidence":1.0}
```

`target_station` is empty and `confidence` is `0.0` until Nav2 confirms arrival at a labeled station. At confirmed arrival they become `A`, `B`, or `C` and `1.0`. Here confidence means confirmed arrival, not an AI classifier probability.

## Match the supplied block diagram

- Set `TCP Listen` to port `5000`. If the VI supports a bind-address choice, listen on the Windows network interface, not loopback only, when ROS runs in WSL.
- Keep `TCP Read` mode at `CRLF`. Increase its byte limit from `100` to `4096`; a JSON record can exceed 100 bytes. Increase its timeout from `100` ms to about `1000` ms. Treat TCP timeout error 56 as an idle read and continue the loop; preserve other socket errors.
- The Unflatten From JSON type cluster must contain exactly `target_station` (String) and `confidence` (DBL), matching the sender's two keys and their types. Keep the decoded `target_station` wire connected to the A/B/C Case Structure. The Default case should turn all three lamps off.
- The A/B/C cases should turn on only their matching LED. This packet reports the most recently confirmed station, not the next planned goal, so a lamp will not turn on merely because Nav2 has selected that destination.
- `Waveform Chart` can plot the decoded `confidence` value to show 0 before arrival and 1 after arrival.

The connection-ID tunnels shown at the While Loop boundary can pass the fixed TCP connection through each iteration; shift registers are optional for that unchanged value. The error wire should continue through the read/timeout handling and close the connection after the loop. For reliable recovery after LabVIEW itself loses the TCP client, add an outer listen/accept loop or restart the VI; the Python client retries connections every two seconds.

## Startup

1. Start `app.py`; its ROS node waits without connecting until configured.
2. Run the VI so `TCP Listen` opens port 5000.
3. In the app's **LabVIEW TCP** tab, set the Windows machine's reachable IP and port 5000, then press **KẾT NỐI**. If the app connects before the VI is ready, it retries automatically.

For a LabVIEW VI running on Windows while ROS runs in WSL, use the Windows host's reachable LAN/WSL address (the app currently defaults to `192.168.137.240`), not `127.0.0.1` unless localhost forwarding is confirmed for that setup.
