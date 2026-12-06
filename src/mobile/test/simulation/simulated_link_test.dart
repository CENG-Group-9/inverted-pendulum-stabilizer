import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/communication/pendulum_link.dart';
import 'package:pendulum_mobile_app/simulation/simulated_link.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';

void main() {
  testWidgets('simulated time follows the clock, not the timer period', (
    tester,
  ) async {
    var clock = Duration.zero;
    final link = SimulatedLink(elapsedClock: () => clock);
    final telemetry = <Telemetry>[];
    link.telemetry.listen(telemetry.add);
    await link.connect();
    expect(link.connectionState, LinkConnectionState.connected);

    // Ticks arrive every 20 ms of fake timer time, but the clock says 31 ms passed each time.
    for (var tick = 0; tick < 100; tick++) {
      clock += const Duration(milliseconds: 31);
      await tester.pump(const Duration(milliseconds: 20));
    }
    expect(telemetry.length, greaterThan(90));
    expect(telemetry.last.timeMilliseconds, closeTo(clock.inMilliseconds, 2));
    expect(telemetry.last.timeMilliseconds, greaterThan(3000));

    await link.dispose();
  });

  testWidgets('50 Hz telemetry', (tester) async {
    var clock = Duration.zero;
    final link = SimulatedLink(elapsedClock: () => clock);
    var frames = 0;
    link.telemetry.listen((_) => frames++);
    await link.connect();
    for (var tick = 0; tick < 50; tick++) {
      clock += const Duration(milliseconds: 20);
      await tester.pump(const Duration(milliseconds: 20));
    }
    expect(frames, 50);
    await link.dispose();
  });
}
