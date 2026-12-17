package org.firstinspires.ftc.teamcode.opmodes;

/** Fixed-size one-millisecond histogram. Percentiles are approximate; max keeps full precision. */
final class LoopTiming {
  private final long[] counts = new long[251];
  private long samples;
  private double maximum;

  void sample(double milliseconds) {
    if (!(milliseconds > 0)) return;
    counts[Math.min(counts.length - 1, (int) Math.ceil(milliseconds))]++;
    samples++;
    maximum = Math.max(maximum, milliseconds);
  }

  double percentile(double fraction) {
    if (samples == 0) return Double.NaN;
    long rank = (long) Math.ceil(samples * fraction);
    long seen = 0;
    for (int i = 0; i < counts.length; i++) {
      seen += counts[i];
      if (seen >= rank) return i;
    }
    return Double.NaN;
  }

  double maximum() {
    return maximum;
  }
}
