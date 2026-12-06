import 'dart:async';

import 'package:material_ui/material_ui.dart';

import 'twin_painter.dart';
import 'twin_projection.dart';

/// The 3D twin with touch camera control: drag orbits, pinch zooms, double-tap resets.
class TwinView extends StatefulWidget {
  const TwinView({
    super.key,
    required this.cartPositionMeters,
    required this.rodAngleRadians,
    this.targetCartPositionMeters,
    required this.isDimmed,
  });

  final double cartPositionMeters;
  final double rodAngleRadians;
  final double? targetCartPositionMeters;
  final bool isDimmed;

  @override
  State<TwinView> createState() => _TwinViewState();
}

class _TwinViewState extends State<TwinView> {
  static const double _degreesPerPixelYaw = 0.45;
  static const double _degreesPerPixelPitch = 0.3;

  // Only yaw, pitch and zoom are used; the canvas size comes from the painter.
  TwinCamera _camera = const TwinCamera(canvasSize: Size.zero);
  double _zoomAtGestureStart = 1;

  // Double-tap detection works on raw pointer events: a double-tap recognizer would lose the
  // gesture arena to the scale recognizer on touch and with a mouse.
  static const Duration _doubleTapWindow = Duration(milliseconds: 300);
  static const double _tapSlopPixels = 18;
  final Map<int, Offset> _pointerDownPositions = {};
  final Set<int> _movedPointers = {};
  Timer? _doubleTapTimer;
  Offset? _firstTapPosition;

  // The camera fit follows the canvas size only when it changes by more than this many pixels,
  // so a 1-2 px layout change never shows up as a zoom.
  static const double _fitToleranceDeviceIndependentPixels = 6;
  Size? _fitSize;

  Size _stableFitSize(Size actual) {
    final current = _fitSize;
    if (current == null ||
        (actual.width - current.width).abs() >
            _fitToleranceDeviceIndependentPixels ||
        (actual.height - current.height).abs() >
            _fitToleranceDeviceIndependentPixels) {
      _fitSize = actual;
      return actual;
    }
    return current;
  }

  @override
  void dispose() {
    _doubleTapTimer?.cancel();
    super.dispose();
  }

  void _onPointerDown(PointerDownEvent event) {
    if (_pointerDownPositions.isNotEmpty) {
      // A second finger: this is a pinch, not a tap.
      _movedPointers.addAll(_pointerDownPositions.keys);
      _movedPointers.add(event.pointer);
    }
    _pointerDownPositions[event.pointer] = event.position;
  }

  void _onPointerMove(PointerMoveEvent event) {
    final start = _pointerDownPositions[event.pointer];
    if (start != null && (event.position - start).distance > _tapSlopPixels) {
      _movedPointers.add(event.pointer);
    }
  }

  void _onPointerCancel(PointerCancelEvent event) {
    _pointerDownPositions.remove(event.pointer);
    _movedPointers.remove(event.pointer);
  }

  void _onPointerUp(PointerUpEvent event) {
    final wasTap =
        _pointerDownPositions.remove(event.pointer) != null &&
        !_movedPointers.remove(event.pointer);
    if (!wasTap) return;
    final first = _firstTapPosition;
    if (_doubleTapTimer?.isActive == true &&
        first != null &&
        (event.position - first).distance <= _tapSlopPixels * 3) {
      _doubleTapTimer!.cancel();
      _firstTapPosition = null;
      _resetView();
      return;
    }
    _firstTapPosition = event.position;
    _doubleTapTimer?.cancel();
    _doubleTapTimer = Timer(_doubleTapWindow, () => _firstTapPosition = null);
  }

  void _onScaleStart(ScaleStartDetails details) {
    _zoomAtGestureStart = _camera.zoom;
  }

  void _onScaleUpdate(ScaleUpdateDetails details) {
    setState(() {
      // Dragging right swings the view right, so the camera moves left.
      _camera = _camera.orbitedBy(
        deltaYawDegrees: -details.focalPointDelta.dx * _degreesPerPixelYaw,
        deltaPitchDegrees: details.focalPointDelta.dy * _degreesPerPixelPitch,
      );
      if (details.pointerCount >= 2) {
        _camera = _camera.withZoom(_zoomAtGestureStart * details.scale);
      }
    });
  }

  void _resetView() =>
      setState(() => _camera = const TwinCamera(canvasSize: Size.zero));

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final dark = theme.brightness == Brightness.dark;
    return Listener(
      behavior: HitTestBehavior.opaque,
      onPointerDown: _onPointerDown,
      onPointerMove: _onPointerMove,
      onPointerUp: _onPointerUp,
      onPointerCancel: _onPointerCancel,
      child: GestureDetector(
        key: const ValueKey('twin-view'),
        behavior: HitTestBehavior.opaque,
        onScaleStart: _onScaleStart,
        onScaleUpdate: _onScaleUpdate,
        child: Stack(
          fit: StackFit.expand,
          children: [
            // Positioned: the parent measures intrinsic heights, which a LayoutBuilder rejects.
            Positioned.fill(
              child: LayoutBuilder(
                builder: (context, constraints) {
                  final fitSize = _stableFitSize(constraints.biggest);
                  return OverflowBox(
                    minWidth: fitSize.width,
                    maxWidth: fitSize.width,
                    minHeight: fitSize.height,
                    maxHeight: fitSize.height,
                    child: CustomPaint(
                      size: fitSize,
                      painter: TwinPainter(
                        cartPositionMeters: widget.cartPositionMeters,
                        rodAngleRadians: widget.rodAngleRadians,
                        targetCartPositionMeters:
                            widget.targetCartPositionMeters,
                        isDimmed: widget.isDimmed,
                        neon: dark,
                        yawDegrees: _camera.yawDegrees,
                        pitchDegrees: _camera.pitchDegrees,
                        zoom: _camera.zoom,
                      ),
                    ),
                  );
                },
              ),
            ),
            // Light theme: the original hint. Dark theme: smaller and dimmer.
            Positioned(
              key: const ValueKey('twin-gesture-hint'),
              left: dark ? 10 : 8,
              bottom: dark ? 3 : 6,
              child: Text(
                'Drag: rotate · Pinch: zoom · Double-tap: reset',
                style: TextStyle(
                  fontSize: dark ? 9 : 10,
                  color: theme.colorScheme.onSurface.withValues(
                    alpha: dark ? 0.32 : 0.5,
                  ),
                ),
              ),
            ),
          ],
        ),
      ),
    );
  }
}
