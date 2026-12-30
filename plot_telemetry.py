import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("telemetry.csv")
t = df["Time_ms"] / 1000.0  # seconds

fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 7), sharex=True)

ax1.plot(t, df["Target_Vel_cps"], label="Target Velocity (cps)", linestyle="--")
ax1.plot(t, df["Meas_Vel_cps"], label="Measured Velocity (cps)")
ax1.set_ylabel("Velocity (cps)")
ax1.set_title("ESP32-S3 Dual-Core Motor Control Telemetry")
ax1.legend(loc="upper right")
ax1.grid(True, alpha=0.3)

ax2.plot(t, df["PWM_Pct"], color="tab:green", label="PWM Duty (%)")
ax2.axhline(0, color="gray", linewidth=0.8)
ax2.set_ylim(-110, 110)
ax2.set_ylabel("PWM (%)")
ax2.legend(loc="upper right")
ax2.grid(True, alpha=0.3)

ax3.step(t, df["Fault"], where="post", color="tab:red", label="Fault Flag")
ax3.set_ylim(-0.1, 1.2)
ax3.set_yticks([0, 1])
ax3.set_ylabel("Fault")
ax3.set_xlabel("Time (s)")
ax3.legend(loc="upper right")
ax3.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig("telemetry_plot.png", dpi=150)
plt.show()