import 'dart:math' as math;

import 'package:flutter/widgets.dart';

import '../simulation/simulation_constants.dart';
import '../communication/protocol.dart';
import 'twin_projection.dart';

/// Colours of every rig part in one theme.
class TwinPalette {
  const TwinPalette({
    required this.rail,
    required this.slot,
    required this.stand,
    required this.steel,
    required this.motorCan,
    required this.motorCap,
    required this.belt,
    this.beltHighlight,
    required this.cart,
    required this.wheel,
    required this.encoder,
    required this.endStop,
    required this.bumper,
    required this.target,
    required this.targetStripeAlpha,
    required this.hub,
    required this.rod,
    required this.rodOutline,
    required this.rodOutlinePixels,
    required this.floor,
    required this.grid,
    required this.gridPixels,
    this.floorAccent,
    this.floorPool,
    required this.shadow,
    required this.shadowBlurSigma,
    required this.edge,
    this.rim,
    this.wrapPulleys = false,
  });

  /// V-slot rail profile.
  final Color rail;
  final Color slot;

  /// Legs, feet, beam, idler block, motor bracket, belt clamp and encoder bracket.
  final Color stand;

  /// Pulleys, gearbox and shafts.
  final Color steel;
  final Color motorCan;
  final Color motorCap;
  final Color belt;

  /// Lit top edge of the belt; null draws the belt in one colour.
  final Color? beltHighlight;
  final Color cart;
  final Color wheel;
  final Color encoder;
  final Color endStop;
  final Color bumper;
  final Color target;
  final double targetStripeAlpha;
  final Color hub;
  final Color rod;
  final Color rodOutline;
  final double rodOutlinePixels;
  final Color floor;
  final Color grid;
  final double gridPixels;

  /// Grid line under the rail; null draws it like the rest of the grid.
  final Color? floorAccent;

  /// Soft pool of light on the floor under the rig; null for none.
  final Color? floorPool;
  final Color shadow;

  /// Zero: hard shadows.
  final double shadowBlurSigma;

  /// Thin stroke around every face.
  final Color edge;

  /// Silhouette highlight of the dark parts (motor, wheels, bumpers, encoder); null for none.
  final Color? rim;

  /// Paints the belt around the outer half of each pulley.
  final bool wrapPulleys;

  /// The original look of the app (light theme). Do not change these values.
  static const TwinPalette light = TwinPalette(
    rail: Color(0xFF8A96A3),
    slot: Color(0xFF3A4048),
    stand: Color(0xFF5D6872),
    steel: Color(0xFF8A96A3),
    motorCan: Color(0xFF30363C),
    motorCap: Color(0xFF5D6872),
    belt: Color(0xFF111111),
    cart: Color(0xFF2F7DD1),
    wheel: Color(0xFF1F2328),
    encoder: Color(0xFF9A8F6A),
    endStop: Color(0xFFC0392B),
    bumper: Color(0xFF1E1E1E),
    target: Color(0xFFF1C40F),
    targetStripeAlpha: 0.85,
    hub: Color(0xFF34495E),
    rod: Color(0xFFD3DAE1),
    rodOutline: Color(0xFF2C333A),
    rodOutlinePixels: 1.5,
    floor: Color(0x1F808080),
    grid: Color(0x33808080),
    gridPixels: 0.6,
    shadow: Color(0x24000000),
    shadowBlurSigma: 0,
    edge: Color(0x40000000),
  );

  /// Dark theme: clear anodised rail as the bright part, a graphite stand (tinted toward the
  /// site's surfaces) that recedes, black rubber belt, neon accents on the cart, the pivot and
  /// the target.
  static const TwinPalette dark = TwinPalette(
    rail: Color(0xFFA7B0BB),
    slot: Color(0xFF23272E),
    stand: Color(0xFF635F72),
    steel: Color(0xFFB4BCC6),
    motorCan: Color(0xFF2E3238),
    motorCap: Color(0xFF474D56),
    belt: Color(0xFF2A2C31),
    beltHighlight: Color(0xFF7C8390),
    cart: Color(0xFFB026FF),
    wheel: Color(0xFF2B2D33),
    encoder: Color(0xFF3A3F47),
    endStop: Color(0xFFE0283A),
    bumper: Color(0xFF2A2C31),
    target: Color(0xFF4F8CFF),
    targetStripeAlpha: 0.7,
    hub: Color(0xFFFF2D3D),
    rod: Color(0xFFE4E9EF),
    rodOutline: Color(0xFF0B0A0D),
    rodOutlinePixels: 1,
    floor: Color(0xB31B1821),
    grid: Color(0x14FFFFFF),
    gridPixels: 0.5,
    floorAccent: Color(0x40B026FF),
    floorPool: Color(0xD9241D2E),
    shadow: Color(0x73000000),
    shadowBlurSigma: 5,
    edge: Color(0x59000000),
    rim: Color(0xB37C8390),
    wrapPulleys: true,
  );
}

/// An axis-aligned box in world metres.
class TwinBounds {
  const TwinBounds(this.min, this.max);

  final WorldPoint min;
  final WorldPoint max;

  double minOn(int axis) => switch (axis) {
    0 => min.x,
    1 => min.y,
    _ => min.z,
  };

  double maxOn(int axis) => switch (axis) {
    0 => max.x,
    1 => max.y,
    _ => max.z,
  };

  WorldPoint get centre =>
      WorldPoint((min.x + max.x) / 2, (min.y + max.y) / 2, (min.z + max.z) / 2);

  /// Ray parameter where `origin + t * direction` enters the box, or null when it misses.
  double? rayEntry(WorldPoint origin, WorldPoint direction) {
    var enter = -double.infinity;
    var exit = double.infinity;
    for (var axis = 0; axis < 3; axis++) {
      final start = switch (axis) {
        0 => origin.x,
        1 => origin.y,
        _ => origin.z,
      };
      final step = switch (axis) {
        0 => direction.x,
        1 => direction.y,
        _ => direction.z,
      };
      if (step.abs() < 1e-12) {
        if (start < minOn(axis) || start > maxOn(axis)) return null;
        continue;
      }
      var near = (minOn(axis) - start) / step;
      var far = (maxOn(axis) - start) / step;
      if (near > far) (near, far) = (far, near);
      enter = math.max(enter, near);
      exit = math.min(exit, far);
    }
    if (enter > exit || exit <= 0) return null;
    return enter;
  }

  @override
  String toString() =>
      'TwinBounds((${min.x}, ${min.y}, ${min.z}), (${max.x}, ${max.y}, ${max.z}))';
}

/// One convex part of the rig, ready to paint: its visible faces never overlap each other,
/// so only the order between parts matters.
class TwinSceneObject {
  TwinSceneObject._(
    this._painter, {
    required this.id,
    required this.bounds,
    required this.screenRect,
    required this.footprint,
    required this.footprintMargin,
    required this.depth,
    required this.faceCount,
    required this.decals,
    this.drawAfter,
  });

  final String id;
  final TwinBounds bounds;

  /// Canvas rectangle that holds everything this part paints.
  final Rect screenRect;

  /// Outline of the projected bounds on the canvas (a convex polygon).
  final List<Offset> footprint;

  /// Pixels this part may paint outside [footprint] (strokes, minimum line widths).
  final double footprintMargin;

  /// Whether this part and [other] may cover the same pixels.
  bool overlapsOnScreen(TwinSceneObject other) => screenOverlap(other) > 0;

  /// How deep (pixels, margins included) the footprints of this part and [other] overlap;
  /// zero or less when they do not. Parts that only touch overlap by about their margins.
  double screenOverlap(TwinSceneObject other) {
    if (!screenRect.overlaps(other.screenRect)) return 0;
    final margin = footprintMargin + other.footprintMargin;
    return math.min(
      _overlapDepth(footprint, other.footprint, margin),
      _overlapDepth(other.footprint, footprint, margin),
    );
  }

  /// Depth of the bounds centre (larger = farther).
  final double depth;

  /// Paths and lines this part paints.
  final int faceCount;

  /// Names of the surface details painted with this part (the rail slots).
  final List<String> decals;

  /// The part that must always be painted before this one (the rod for its pivot hub).
  final String? drawAfter;
  final void Function(Canvas canvas) _painter;

  void paint(Canvas canvas) => _painter(canvas);
}

/// The rig for one camera, in paint order (far to near).
class TwinScene {
  const TwinScene(this.objects, this.cameraPosition);

  final List<TwinSceneObject> objects;
  final WorldPoint cameraPosition;

  int get faceCount =>
      objects.fold(0, (total, object) => total + object.faceCount);

  int indexOf(String id) => objects.indexWhere((object) => object.id == id);

  TwinSceneObject byId(String id) =>
      objects.firstWhere((object) => object.id == id);
}

// Rig dimensions in metres (mechanical drawings; stand and motor sizes are approximate).
// Every part is a separate solid; parts may touch but never overlap, so a separating plane
// always exists between two of them and decides which one is painted first.
const double _railHalfLength = railTotalLengthMeters / 2;
const double _railProfileHeight = 0.02;
const double _railProfileHalfDepth = 0.02;
const double _railBottom = railTopHeightMeters - _railProfileHeight;
const double _beamHeight = 0.03;
const double _beamHalfDepth = 0.03;
const double _beamHalfLength = 0.45;
const double _beamBottom = _railBottom - _beamHeight;
const double _legHalfSize = 0.02;
const double _legCentreX = 0.36;
const double _footHeight = 0.02;
const double _footHalfWidth = 0.025;
const double _footHalfDepth = 0.12;
const double _cartHalfWidth = 0.045;
const double _cartPlateThickness = 0.006;
const double _cartPlateHalfDepth = 0.0375;
const double _wheelRadius = 0.012;
const double _wheelThickness = 0.008;
const double _wheelOffsetX = 0.03;
const double _wheelOffsetZ = 0.022;
const double _cartPlateBottom = railTopHeightMeters + 2 * _wheelRadius;
// Plate centre: on top of the four wheels that ride on the rail. The rod pivot sits here.
const double _cartPlateCentreY = _cartPlateBottom + _cartPlateThickness / 2;
const double _encoderRadius = 0.02;
const double _encoderFront = 0.075;
const double _encoderBack = 0.04;
const double _encoderShaftRadius = 0.003;
const double _hubRadius = 0.009;
const double _hubThickness = 0.012;
const double _hubBack = pivotOffsetFromRailMeters - _hubThickness / 2;

/// Height of the pulley axles.
const double _beltHeight = 0.4805;
const double _pulleyDrawnRadius = pulleyRadiusMeters * 1.4;
const double _pulleyHalfThickness = 0.006;
const double _pulleyCentreX = _railHalfLength + 0.025;
const double _beltThickness = 0.0015;
const double _beltHalfWidth = 0.003;
const double _beltWidth = 0.006;
const double _beltTopRunBottom = _beltHeight + _pulleyDrawnRadius;
const double _beltBottomRunTop = _beltHeight - _pulleyDrawnRadius;
const double _clampHalfWidth = 0.015;

/// Slot through the end stops and bumpers that the belt runs through.
const double _slotHalfWidth = 0.0035;
const double _slotTop = 0.4915;
// JGB37-520 gear motor: 37 mm diameter, gearbox 25 mm, motor can 50 mm, encoder cap 15 mm.
const double _motorRadius = 0.0185;

const WorldPoint _lightDirection = WorldPoint(-0.35, 0.8, 0.5);

/// Dark theme lighting: a key light from the upper left front and a cool fill from behind.
final WorldPoint _darkLight = _lightDirection.normalized();
final WorldPoint _darkFill = const WorldPoint(0.55, 0.15, -0.8).normalized();

/// Dark theme key-light brightness of a face with this outward normal: about 1 on top faces,
/// 0.77 on front faces, 0.64 on left faces and 0.36 on faces turned away from the light, so
/// neighbouring faces of a box separate clearly.
double twinDarkDiffuse(WorldPoint normal) =>
    0.36 + 0.82 * math.max(0.0, normal.normalized().dot(_darkLight));

/// Colour of a moving part while the twin is dimmed (no telemetry, fault). The light theme
/// keeps its original see-through parts. The dark theme mixes the colour toward the backdrop
/// and keeps it opaque, so parts behind never show through the ones in front.
Color twinDimmedColor(
  Color color, {
  required bool neon,
  required double opacity,
}) {
  if (opacity >= 1) return color;
  if (!neon) return color.withValues(alpha: color.a * opacity);
  return Color.lerp(
    color,
    TwinPainter.darkBackdropBottomColor,
    1 - opacity,
  )!.withValues(alpha: color.a);
}

const int _cylinderSides = 16;
final List<double> _rimSin = [
  for (var index = 0; index <= _cylinderSides; index++)
    math.sin(2 * math.pi * index / _cylinderSides),
];
final List<double> _rimCos = [
  for (var index = 0; index <= _cylinderSides; index++)
    math.cos(2 * math.pi * index / _cylinderSides),
];

/// Keeps a drawn position on the rail, whatever the device reports.
double _onRail(double positionMeters) => positionMeters
    .clamp(-railHalfTravelMeters, railHalfTravelMeters)
    .toDouble();

/// Builds the rig for one camera as convex parts in a paint order that is correct from every
/// orbit angle: for each pair of parts that overlap on screen, an axis-aligned plane between
/// them decides which one is nearer (the part on the camera's side is painted later).
TwinScene buildTwinScene({
  required TwinCamera camera,
  required double cartPositionMeters,
  required double rodAngleRadians,
  double? targetCartPositionMeters,
  bool isDimmed = false,
  bool neon = false,
}) {
  final builder = _SceneBuilder(
    camera.basis(),
    neon ? TwinPalette.dark : TwinPalette.light,
    neon: neon,
    opacity: isDimmed ? 0.45 : 1.0,
  );
  builder.buildRig(
    cartX: _onRail(cartPositionMeters),
    rodAngleRadians: rodAngleRadians,
    targetX: targetCartPositionMeters == null
        ? null
        : _onRail(targetCartPositionMeters),
  );
  return TwinScene(
    _orderObjects(builder.objects, builder.basis.position),
    builder.basis.position,
  );
}

/// Draws the real rig (stand, V-slot rail, DC gear motor, belt, end stops, plate cart on V-wheels,
/// angle encoder, aluminium rod) with an orbit camera.
class TwinPainter extends CustomPainter {
  TwinPainter({
    required this.cartPositionMeters,
    required this.rodAngleRadians,
    this.targetCartPositionMeters,
    required this.isDimmed,
    this.neon = false,
    this.yawDegrees = TwinCamera.defaultYawDegrees,
    this.pitchDegrees = TwinCamera.defaultPitchDegrees,
    this.zoom = 1,
  });

  final double cartPositionMeters;
  final double rodAngleRadians;

  /// Null when the device does not report a target: no target marker is drawn.
  final double? targetCartPositionMeters;
  final bool isDimmed;

  /// Dark theme: the site's dark palette with key, fill and specular lighting.
  final bool neon;
  final double yawDegrees;
  final double pitchDegrees;
  final double zoom;

  // Dark theme colours that other widgets and tests refer to.
  /// GT2 belt rubber in the dark theme.
  static Color get darkBeltColor => TwinPalette.dark.belt;

  /// Lit top edge of the dark belt: what separates it from the backdrop and the rail.
  static Color get darkBeltEdgeColor => TwinPalette.dark.beltHighlight!;
  static Color get darkSteelColor => TwinPalette.dark.rail;
  static Color get darkStandColor => TwinPalette.dark.stand;
  static Color get darkMotorColor => TwinPalette.dark.motorCan;

  /// Silhouette highlight of the dark parts (motor, wheels, bumpers, encoder).
  static Color get darkRimColor => TwinPalette.dark.rim!.withValues(alpha: 1);

  /// Backdrop of the twin panel in the dark theme: darker toward the floor.
  static const Color darkBackdropTopColor = Color(0xFF141118);
  static const Color darkBackdropBottomColor = Color(0xFF0C0B0F);

  /// Soft pool of light behind the rig, for the panel backdrop.
  static const Color darkStagePoolColor = Color(0xD9241D2E);

  TwinPalette get _palette => neon ? TwinPalette.dark : TwinPalette.light;

  @override
  void paint(Canvas canvas, Size size) {
    final camera = TwinCamera(
      canvasSize: size,
      yawDegrees: yawDegrees,
      pitchDegrees: pitchDegrees,
      zoom: zoom,
    );
    final scene = buildTwinScene(
      camera: camera,
      cartPositionMeters: cartPositionMeters,
      rodAngleRadians: rodAngleRadians,
      targetCartPositionMeters: targetCartPositionMeters,
      isDimmed: isDimmed,
      neon: neon,
    );
    final basis = camera.basis();
    _paintFloor(canvas, basis);
    _paintTargetStripe(canvas, basis);
    _paintShadows(canvas, basis);
    for (final object in scene.objects) {
      object.paint(canvas);
    }
  }

  Path _floorPath(TwinCameraBasis basis, List<WorldPoint> corners) => Path()
    ..addPolygon([
      for (final corner in corners) basis.project(corner).offset,
    ], true);

  void _paintFloor(Canvas canvas, TwinCameraBasis basis) {
    final palette = _palette;
    const halfWidth = 0.7;
    const halfDepth = 0.4;
    final floor = _floorPath(basis, const [
      WorldPoint(-halfWidth, 0, -halfDepth),
      WorldPoint(halfWidth, 0, -halfDepth),
      WorldPoint(halfWidth, 0, halfDepth),
      WorldPoint(-halfWidth, 0, halfDepth),
    ]);
    final pool = palette.floorPool;
    if (pool == null) {
      canvas.drawPath(floor, Paint()..color = palette.floor);
    } else {
      // A lit stage under the rig that fades out toward the floor edges.
      final centre = basis.project(const WorldPoint(0, 0, 0)).offset;
      var radius = 1.0;
      for (final edge in const [
        WorldPoint(halfWidth, 0, 0),
        WorldPoint(-halfWidth, 0, 0),
        WorldPoint(0, 0, halfDepth),
        WorldPoint(0, 0, -halfDepth),
      ]) {
        radius = math.max(
          radius,
          (basis.project(edge).offset - centre).distance,
        );
      }
      canvas.drawPath(
        floor,
        Paint()
          ..shader = RadialGradient(
            colors: [
              pool,
              palette.floor,
              palette.floor.withValues(alpha: palette.floor.a * 0.3),
            ],
            stops: const [0, 0.5, 1],
          ).createShader(Rect.fromCircle(center: centre, radius: radius)),
      );
    }
    final gridPaint = Paint()
      ..style = PaintingStyle.stroke
      ..strokeWidth = palette.gridPixels
      ..color = palette.grid;
    for (var index = -3; index <= 3; index++) {
      final x = index * 0.2;
      canvas.drawLine(
        basis.project(WorldPoint(x, 0, -halfDepth)).offset,
        basis.project(WorldPoint(x, 0, halfDepth)).offset,
        gridPaint,
      );
    }
    final accent = palette.floorAccent;
    for (var index = -2; index <= 2; index++) {
      final z = index * 0.2;
      canvas.drawLine(
        basis.project(WorldPoint(-halfWidth, 0, z)).offset,
        basis.project(WorldPoint(halfWidth, 0, z)).offset,
        index == 0 && accent != null
            ? (Paint()
                ..style = PaintingStyle.stroke
                ..strokeWidth = 0.8
                ..color = accent)
            : gridPaint,
      );
    }
  }

  /// Stripe on the table at the target position.
  void _paintTargetStripe(Canvas canvas, TwinCameraBasis basis) {
    final targetMeters = targetCartPositionMeters;
    if (targetMeters == null) return;
    final palette = _palette;
    final targetX = _onRail(targetMeters);
    canvas.drawPath(
      _floorPath(basis, [
        WorldPoint(targetX - 0.006, 0.001, -0.14),
        WorldPoint(targetX + 0.006, 0.001, -0.14),
        WorldPoint(targetX + 0.006, 0.001, 0.14),
        WorldPoint(targetX - 0.006, 0.001, 0.14),
      ]),
      Paint()
        ..color = palette.target.withValues(alpha: palette.targetStripeAlpha),
    );
  }

  /// Soft shadow on the table from a light above and slightly to the left and front.
  void _paintShadows(Canvas canvas, TwinCameraBasis basis) {
    final palette = _palette;
    final cartX = _onRail(cartPositionMeters);
    final pivot = WorldPoint(
      cartX,
      _cartPlateCentreY,
      pivotOffsetFromRailMeters,
    );
    final tip = WorldPoint(
      pivot.x + rodLengthMeters * math.sin(rodAngleRadians),
      pivot.y + rodLengthMeters * math.cos(rodAngleRadians),
      pivot.z,
    );
    WorldPoint onFloor(WorldPoint point) =>
        WorldPoint(point.x + 0.3 * point.y, 0.001, point.z - 0.2 * point.y);
    final blur = palette.shadowBlurSigma > 0
        ? MaskFilter.blur(BlurStyle.normal, palette.shadowBlurSigma)
        : null;
    final shadowPaint = Paint()
      ..color = palette.shadow
      ..maskFilter = blur;

    Path ellipse(WorldPoint centre, double radiusX, double radiusZ) =>
        _floorPath(basis, [
          for (var index = 0; index < 16; index++)
            WorldPoint(
              centre.x + radiusX * math.cos(2 * math.pi * index / 16),
              0.001,
              centre.z + radiusZ * math.sin(2 * math.pi * index / 16),
            ),
        ]);

    canvas.drawPath(
      _floorPath(basis, [
        onFloor(const WorldPoint(-_railHalfLength, railTopHeightMeters, -0.02)),
        onFloor(const WorldPoint(_railHalfLength, railTopHeightMeters, -0.02)),
        onFloor(const WorldPoint(_railHalfLength, railTopHeightMeters, 0.02)),
        onFloor(const WorldPoint(-_railHalfLength, railTopHeightMeters, 0.02)),
      ]),
      shadowPaint,
    );
    final cartShadow = onFloor(WorldPoint(cartX, _cartPlateCentreY, 0));
    canvas.drawPath(ellipse(cartShadow, 0.05, 0.035), shadowPaint);
    canvas.drawLine(
      basis.project(onFloor(pivot)).offset,
      basis.project(onFloor(tip)).offset,
      Paint()
        ..color = palette.shadow
        ..strokeWidth = 4
        ..strokeCap = StrokeCap.round
        ..maskFilter = blur,
    );
  }

  @override
  bool shouldRepaint(TwinPainter oldDelegate) =>
      oldDelegate.cartPositionMeters != cartPositionMeters ||
      oldDelegate.rodAngleRadians != rodAngleRadians ||
      oldDelegate.targetCartPositionMeters != targetCartPositionMeters ||
      oldDelegate.isDimmed != isDimmed ||
      oldDelegate.neon != neon ||
      oldDelegate.yawDegrees != yawDegrees ||
      oldDelegate.pitchDegrees != pitchDegrees ||
      oldDelegate.zoom != zoom;
}

class _Face {
  const _Face(this.points, this.color);

  final List<Offset> points;
  final Color color;
}

class _Stroke {
  const _Stroke(this.start, this.end, this.pixels, this.color);

  final Offset start;
  final Offset end;
  final double pixels;
  final Color color;
}

/// Turns parts into culled, shaded faces. The paints and the path are shared by every part.
class _SceneBuilder {
  _SceneBuilder(
    this.basis,
    this.palette, {
    required this.neon,
    required this.opacity,
  });

  final TwinCameraBasis basis;
  final TwinPalette palette;
  final bool neon;
  final double opacity;
  final List<TwinSceneObject> objects = [];

  final Paint _fill = Paint();
  final Paint _edge = Paint()
    ..style = PaintingStyle.stroke
    ..strokeWidth = 0.7;
  final Paint _rim = Paint()
    ..style = PaintingStyle.stroke
    ..strokeWidth = 0.8
    ..strokeJoin = StrokeJoin.round;
  final Paint _line = Paint();
  final Path _path = Path();

  WorldPoint get _camera => basis.position;

  Color _dim(Color color) =>
      twinDimmedColor(color, neon: neon, opacity: opacity);

  /// Fixed light in the world, so shading stays consistent while the camera orbits.
  Color _shade(Color color, WorldPoint normal, WorldPoint centre) {
    if (!neon) {
      // The original shading of the light theme.
      final light = _lightDirection.normalized();
      final brightness =
          0.55 + 0.6 * math.max(0, normal.normalized().dot(light));
      double scaled(double channel) => math.min(1, channel * brightness);
      return Color.from(
        alpha: color.a,
        red: scaled(color.r),
        green: scaled(color.g),
        blue: scaled(color.b),
      );
    }
    final unit = normal.normalized();
    final diffuse = twinDarkDiffuse(unit);
    final fill = 0.06 * math.max(0, unit.dot(_darkFill));
    final view = (_camera - centre).normalized();
    final half = WorldPoint(
      _darkLight.x + view.x,
      _darkLight.y + view.y,
      _darkLight.z + view.z,
    ).normalized();
    final specular =
        0.22 * math.pow(math.max(0, unit.dot(half)), 20).toDouble();
    double channel(double base, double fillTint) {
      final lit = math.min(1.0, base * diffuse + fillTint * fill);
      return lit + (1 - lit) * specular;
    }

    return Color.from(
      alpha: color.a,
      red: channel(color.r, 0x4F / 255),
      green: channel(color.g, 0x8C / 255),
      blue: channel(color.b, 1),
    );
  }

  Rect _rectOf(Iterable<Offset> points, double inflate) {
    var left = double.infinity;
    var top = double.infinity;
    var right = -double.infinity;
    var bottom = -double.infinity;
    for (final point in points) {
      left = math.min(left, point.dx);
      right = math.max(right, point.dx);
      top = math.min(top, point.dy);
      bottom = math.max(bottom, point.dy);
    }
    return Rect.fromLTRB(left, top, right, bottom).inflate(inflate);
  }

  void _paintFaces(
    Canvas canvas,
    List<_Face> faces,
    List<Offset>? rim,
    List<_Stroke> decals,
  ) {
    _edge.color = palette.edge;
    for (final face in faces) {
      _path
        ..reset()
        ..addPolygon(face.points, true);
      _fill.color = face.color;
      canvas.drawPath(_path, _fill);
      canvas.drawPath(_path, _edge);
    }
    for (final decal in decals) {
      _line
        ..color = decal.color
        ..strokeWidth = decal.pixels
        ..strokeCap = StrokeCap.butt;
      canvas.drawLine(decal.start, decal.end, _line);
    }
    final rimColor = palette.rim;
    if (rim != null && rimColor != null) {
      _path
        ..reset()
        ..addPolygon(rim, true);
      _rim.color = _dim(rimColor);
      canvas.drawPath(_path, _rim);
    }
  }

  void _add({
    required String id,
    required TwinBounds bounds,
    required double margin,
    required int faceCount,
    required void Function(Canvas canvas) painter,
    List<Offset>? projectedCorners,
    List<String> decals = const [],
    String? drawAfter,
  }) {
    final corners =
        projectedCorners ??
        [
          for (var index = 0; index < 8; index++)
            basis
                .project(
                  WorldPoint(
                    index & 1 == 0 ? bounds.min.x : bounds.max.x,
                    index & 2 == 0 ? bounds.min.y : bounds.max.y,
                    index & 4 == 0 ? bounds.min.z : bounds.max.z,
                  ),
                )
                .offset,
        ];
    final footprint = _convexHull(corners);
    objects.add(
      TwinSceneObject._(
        painter,
        id: id,
        bounds: bounds,
        screenRect: _rectOf(footprint, margin),
        footprint: footprint,
        footprintMargin: margin,
        depth: basis.depthOf(bounds.centre),
        faceCount: faceCount,
        decals: decals,
        drawAfter: drawAfter,
      ),
    );
  }

  // Box corners: bit 0 = max x, bit 1 = max y, bit 2 = max z.
  static const List<(List<int>, WorldPoint)> _boxFaces = [
    ([2, 3, 7, 6], WorldPoint(0, 1, 0)),
    ([4, 5, 1, 0], WorldPoint(0, -1, 0)),
    ([4, 5, 7, 6], WorldPoint(0, 0, 1)),
    ([1, 0, 2, 3], WorldPoint(0, 0, -1)),
    ([5, 1, 3, 7], WorldPoint(1, 0, 0)),
    ([0, 4, 6, 2], WorldPoint(-1, 0, 0)),
  ];

  void box(
    String id,
    WorldPoint min,
    WorldPoint max,
    Color color, {
    bool rim = false,
    List<_Stroke> Function()? decals,
    List<String> decalNames = const [],
  }) {
    final corners = [
      for (var index = 0; index < 8; index++)
        WorldPoint(
          index & 1 == 0 ? min.x : max.x,
          index & 2 == 0 ? min.y : max.y,
          index & 4 == 0 ? min.z : max.z,
        ),
    ];
    final projected = [
      for (final corner in corners) basis.project(corner).offset,
    ];
    final camera = _camera;
    final faces = <_Face>[];
    for (final (indices, normal) in _boxFaces) {
      final visible =
          (normal.x > 0 && camera.x > max.x) ||
          (normal.x < 0 && camera.x < min.x) ||
          (normal.y > 0 && camera.y > max.y) ||
          (normal.y < 0 && camera.y < min.y) ||
          (normal.z > 0 && camera.z > max.z) ||
          (normal.z < 0 && camera.z < min.z);
      if (!visible) continue;
      var centre = const WorldPoint(0, 0, 0);
      for (final index in indices) {
        final corner = corners[index];
        centre = WorldPoint(
          centre.x + corner.x / 4,
          centre.y + corner.y / 4,
          centre.z + corner.z / 4,
        );
      }
      faces.add(
        _Face([
          for (final index in indices) projected[index],
        ], _shade(color, normal, centre)),
      );
    }
    final strokes = decals?.call() ?? const <_Stroke>[];
    final outline = rim && palette.rim != null ? _convexHull(projected) : null;
    _add(
      id: id,
      bounds: TwinBounds(min, max),
      margin: 1,
      projectedCorners: projected,
      faceCount: faces.length + strokes.length + (outline == null ? 0 : 1),
      decals: decalNames,
      painter: (canvas) => _paintFaces(canvas, faces, outline, strokes),
    );
  }

  /// A cylinder along z as two caps and a ring of quads. [ringColor] may recolour a ring quad
  /// by the x part of its outward normal.
  void cylinder(
    String id,
    WorldPoint centre,
    double radius,
    double thickness,
    Color color, {
    Color? Function(double normalX)? ringColor,
    bool rim = false,
    String? drawAfter,
  }) {
    final half = thickness / 2;
    final front = centre.z + half;
    final back = centre.z - half;
    // Rim point i sits at angle 2*pi*i/16 from the top (0, 1, 0), turning toward -x.
    final frontRim = <WorldPoint>[];
    final backRim = <WorldPoint>[];
    for (var index = 0; index < _cylinderSides; index++) {
      final x = centre.x - _rimSin[index] * radius;
      final y = centre.y + _rimCos[index] * radius;
      frontRim.add(WorldPoint(x, y, front));
      backRim.add(WorldPoint(x, y, back));
    }
    final frontProjected = [
      for (final point in frontRim) basis.project(point).offset,
    ];
    final backProjected = [
      for (final point in backRim) basis.project(point).offset,
    ];
    final camera = _camera;
    final faces = <_Face>[];
    if (camera.z > front) {
      faces.add(
        _Face(
          frontProjected,
          _shade(
            color,
            const WorldPoint(0, 0, 1),
            WorldPoint(centre.x, centre.y, front),
          ),
        ),
      );
    }
    if (camera.z < back) {
      faces.add(
        _Face(
          backProjected.reversed.toList(),
          _shade(
            color,
            const WorldPoint(0, 0, -1),
            WorldPoint(centre.x, centre.y, back),
          ),
        ),
      );
    }
    for (var index = 0; index < _cylinderSides; index++) {
      final next = (index + 1) % _cylinderSides;
      final angle = 2 * math.pi * (index + 0.5) / _cylinderSides;
      final normal = WorldPoint(-math.sin(angle), math.cos(angle), 0);
      final quadCentre = WorldPoint(
        (frontRim[index].x + frontRim[next].x) / 2,
        (frontRim[index].y + frontRim[next].y) / 2,
        centre.z,
      );
      if (normal.dot(camera - quadCentre) <= 0) continue;
      final quadColor = ringColor?.call(normal.x) ?? color;
      faces.add(
        _Face([
          backProjected[index],
          backProjected[next],
          frontProjected[next],
          frontProjected[index],
        ], _shade(quadColor, normal, quadCentre)),
      );
    }
    final all = [...frontProjected, ...backProjected];
    final outline = rim && palette.rim != null ? _convexHull(all) : null;
    _add(
      id: id,
      bounds: TwinBounds(
        WorldPoint(centre.x - radius, centre.y - radius, back),
        WorldPoint(centre.x + radius, centre.y + radius, front),
      ),
      margin: 1,
      faceCount: faces.length + (outline == null ? 0 : 1),
      painter: (canvas) =>
          _paintFaces(canvas, faces, outline, const <_Stroke>[]),
      drawAfter: drawAfter,
    );
  }

  /// A thin straight part drawn as a stroke along its centre line (belt run, rod).
  void strip(
    String id,
    TwinBounds bounds,
    WorldPoint start,
    WorldPoint end,
    double widthMeters,
    Color color, {
    double minimumPixels = 1.5,
    Color? outline,
    double outlinePixels = 0,
    Color? topHighlight,
    StrokeCap cap = StrokeCap.butt,
    bool joinsAtStart = false,
    bool joinsAtEnd = false,
  }) {
    final first = basis.project(start);
    final second = basis.project(end);
    final pixels = math.max(
      minimumPixels,
      widthMeters * basis.pixelsPerMeterAt((first.depth + second.depth) / 2),
    );
    var from = first.offset;
    var to = second.offset;
    var highlightOffset = Offset.zero;
    final along = to - from;
    final length = along.distance;
    if (length > 1e-6) {
      final unit = along / length;
      // Pieces of one run overlap by half a pixel, so no seam shows where they meet.
      if (joinsAtStart) from -= unit * 0.5;
      if (joinsAtEnd) to += unit * 0.5;
      if (topHighlight != null) {
        var normal = Offset(-unit.dy, unit.dx);
        if (normal.dy > 0) normal = -normal;
        highlightOffset = normal * math.max(0.0, pixels / 2 - 0.5);
      }
    }
    final extent = pixels / 2 + (outline == null ? 0 : outlinePixels) + 1;
    _add(
      id: id,
      bounds: bounds,
      margin: extent,
      faceCount: 1 + (outline == null ? 0 : 1) + (topHighlight == null ? 0 : 1),
      painter: (canvas) {
        _line.strokeCap = cap;
        if (outline != null) {
          _line
            ..color = outline
            ..strokeWidth = pixels + 2 * outlinePixels;
          canvas.drawLine(from, to, _line);
        }
        _line
          ..color = color
          ..strokeWidth = pixels;
        canvas.drawLine(from, to, _line);
        if (topHighlight != null) {
          _line
            ..color = topHighlight
            ..strokeWidth = 1;
          canvas.drawLine(from + highlightOffset, to + highlightOffset, _line);
        }
      },
    );
  }

  void buildRig({
    required double cartX,
    required double rodAngleRadians,
    required double? targetX,
  }) {
    final p = palette;
    final camera = _camera;

    // Stand: two legs on feet, a beam on the legs and the rail on the beam.
    for (final (side, name) in [(-1.0, 'left'), (1.0, 'right')]) {
      final x = side * _legCentreX;
      box(
        'foot-$name',
        WorldPoint(x - _footHalfWidth, 0, -_footHalfDepth),
        WorldPoint(x + _footHalfWidth, _footHeight, _footHalfDepth),
        p.stand,
      );
      box(
        'leg-$name',
        WorldPoint(x - _legHalfSize, _footHeight, -_legHalfSize),
        WorldPoint(x + _legHalfSize, _beamBottom, _legHalfSize),
        p.stand,
      );
    }
    box(
      'beam',
      const WorldPoint(-_beamHalfLength, _beamBottom, -_beamHalfDepth),
      const WorldPoint(_beamHalfLength, _railBottom, _beamHalfDepth),
      p.stand,
    );

    // V-slot lines on the faces of the 20x40 profile the camera can see: one slot on each
    // 20 mm face, two on each 40 mm face. Painted with the rail, so whatever is nearer
    // covers them.
    final slotNames = <String>[
      if (camera.z > _railProfileHalfDepth) 'slot-front',
      if (camera.z < -_railProfileHalfDepth) 'slot-back',
      if (camera.y > railTopHeightMeters) ...[
        'slot-top-back',
        'slot-top-front',
      ],
      if (camera.y < _railBottom) ...['slot-bottom-back', 'slot-bottom-front'],
    ];
    List<_Stroke> slots() {
      const middleY = railTopHeightMeters - _railProfileHeight / 2;
      const lift = 0.0005;
      _Stroke slot(WorldPoint start, WorldPoint end) {
        final first = basis.project(start);
        final second = basis.project(end);
        final pixels = math.max(
          1.5,
          0.006 * basis.pixelsPerMeterAt((first.depth + second.depth) / 2),
        );
        return _Stroke(first.offset, second.offset, pixels, p.slot);
      }

      return [
        for (final name in slotNames)
          switch (name) {
            'slot-front' => slot(
              const WorldPoint(
                -_railHalfLength,
                middleY,
                _railProfileHalfDepth + lift,
              ),
              const WorldPoint(
                _railHalfLength,
                middleY,
                _railProfileHalfDepth + lift,
              ),
            ),
            'slot-back' => slot(
              const WorldPoint(
                -_railHalfLength,
                middleY,
                -_railProfileHalfDepth - lift,
              ),
              const WorldPoint(
                _railHalfLength,
                middleY,
                -_railProfileHalfDepth - lift,
              ),
            ),
            'slot-top-back' || 'slot-top-front' => slot(
              WorldPoint(
                -_railHalfLength,
                railTopHeightMeters + lift,
                name == 'slot-top-back' ? -0.01 : 0.01,
              ),
              WorldPoint(
                _railHalfLength,
                railTopHeightMeters + lift,
                name == 'slot-top-back' ? -0.01 : 0.01,
              ),
            ),
            _ => slot(
              WorldPoint(
                -_railHalfLength,
                _railBottom - lift,
                name == 'slot-bottom-back' ? -0.01 : 0.01,
              ),
              WorldPoint(
                _railHalfLength,
                _railBottom - lift,
                name == 'slot-bottom-back' ? -0.01 : 0.01,
              ),
            ),
          },
      ];
    }

    box(
      'rail',
      const WorldPoint(-_railHalfLength, _railBottom, -_railProfileHalfDepth),
      const WorldPoint(
        _railHalfLength,
        railTopHeightMeters,
        _railProfileHalfDepth,
      ),
      p.rail,
      decals: slots,
      decalNames: slotNames,
    );

    // End stops (red plate) with rubber bumpers where the cart edge stops at +-420 mm. Both
    // have a slot the belt runs through: a back half, a front half and a bridge above the belt.
    void slotted(
      String id,
      double x0,
      double x1,
      double top,
      double halfDepth,
      Color color, {
      bool rim = false,
    }) {
      box(
        '$id-back',
        WorldPoint(x0, railTopHeightMeters, -halfDepth),
        WorldPoint(x1, top, -_slotHalfWidth),
        color,
        rim: rim,
      );
      box(
        '$id-front',
        WorldPoint(x0, railTopHeightMeters, _slotHalfWidth),
        WorldPoint(x1, top, halfDepth),
        color,
        rim: rim,
      );
      box(
        '$id-bridge',
        WorldPoint(x0, _slotTop, -_slotHalfWidth),
        WorldPoint(x1, top, _slotHalfWidth),
        color,
        rim: rim,
      );
    }

    const bumperInner = railHalfTravelMeters + _cartHalfWidth;
    for (final (side, name) in [(-1.0, 'left'), (1.0, 'right')]) {
      double x(double distance) => side * distance;
      final endStopX = [x(_railHalfLength - 0.015), x(_railHalfLength)]..sort();
      slotted(
        'end-stop-$name',
        endStopX[0],
        endStopX[1],
        railTopHeightMeters + 0.05,
        0.025,
        p.endStop,
      );
      final bumperX = [x(bumperInner), x(bumperInner + 0.02)]..sort();
      slotted(
        'bumper-$name',
        bumperX[0],
        bumperX[1],
        railTopHeightMeters + 0.03,
        0.015,
        p.bumper,
        rim: true,
      );
    }

    // DC gear motor at the right end behind the drive pulley (shaft, gearbox, bracket, motor
    // can, Hall encoder cap), idler at the left end, GT2 belt between the pulleys.
    const motorX = _pulleyCentreX;
    const motorY = _beltHeight;
    void motorPart(
      String id,
      double back,
      double front,
      double radius,
      Color color, {
      bool rim = false,
    }) => cylinder(
      id,
      WorldPoint(motorX, motorY, (back + front) / 2),
      radius,
      front - back,
      color,
      rim: rim,
    );
    motorPart(
      'motor-shaft',
      -0.0075,
      -_pulleyHalfThickness,
      _encoderShaftRadius,
      p.steel,
    );
    motorPart('gearbox', -0.0325, -0.0075, _motorRadius, p.steel);
    box(
      'motor-bracket',
      const WorldPoint(motorX - 0.025, motorY - 0.025, -0.0355),
      const WorldPoint(motorX + 0.025, motorY + 0.025, -0.0325),
      p.stand,
    );
    motorPart(
      'motor-can',
      -0.0855,
      -0.0355,
      _motorRadius,
      p.motorCan,
      rim: true,
    );
    motorPart(
      'motor-cap',
      -0.1005,
      -0.0855,
      _motorRadius * 0.9,
      p.motorCap,
      rim: true,
    );
    final belt = p.belt;
    cylinder(
      'drive-pulley',
      const WorldPoint(_pulleyCentreX, _beltHeight, 0),
      _pulleyDrawnRadius,
      2 * _pulleyHalfThickness,
      p.steel,
      ringColor: p.wrapPulleys
          ? (normalX) => normalX > 1e-9 ? belt : null
          : null,
    );
    box(
      'idler-block',
      const WorldPoint(-_pulleyCentreX - 0.015, _beltHeight - 0.02, -0.0365),
      const WorldPoint(-_pulleyCentreX + 0.015, _beltHeight + 0.02, -0.0065),
      p.stand,
    );
    cylinder(
      'idler-pulley',
      const WorldPoint(-_pulleyCentreX, _beltHeight, 0),
      _pulleyDrawnRadius,
      2 * _pulleyHalfThickness,
      p.steel,
      ringColor: p.wrapPulleys
          ? (normalX) => normalX < -1e-9 ? belt : null
          : null,
    );
    // Each run is cut into pieces at every face it passes (bumpers, end stops, rail ends,
    // pulleys) and every 25 cm, so no piece is both in front of and behind the same part.
    final beltCuts = <double>[
      for (final side in [-1.0, 1.0]) ...[
        side * bumperInner,
        side * (bumperInner + 0.02),
        side * _railHalfLength,
        side * (_pulleyCentreX - _pulleyDrawnRadius),
      ],
      -0.25,
      0,
      0.25,
    ]..sort();
    void beltRun(String id, double x0, double x1, double bottom) {
      final centreY = bottom + _beltThickness / 2;
      final ends = [
        x0,
        for (final cut in beltCuts)
          if (cut > x0 + 1e-4 && cut < x1 - 1e-4) cut,
        x1,
      ];
      for (var piece = 0; piece + 1 < ends.length; piece++) {
        final start = ends[piece];
        final end = ends[piece + 1];
        if (end - start < 1e-4) continue;
        strip(
          '$id-$piece',
          TwinBounds(
            WorldPoint(start, bottom, -_beltHalfWidth),
            WorldPoint(end, bottom + _beltThickness, _beltHalfWidth),
          ),
          WorldPoint(start, centreY, 0),
          WorldPoint(end, centreY, 0),
          _beltWidth,
          belt,
          topHighlight: p.beltHighlight,
          joinsAtStart: piece > 0,
          joinsAtEnd: piece + 2 < ends.length,
        );
      }
    }

    beltRun(
      'belt-bottom',
      -_pulleyCentreX,
      _pulleyCentreX,
      _beltBottomRunTop - _beltThickness,
    );
    // The top run is clamped to the cart: two runs that end at the clamp.
    beltRun(
      'belt-top-left',
      -_pulleyCentreX,
      cartX - _clampHalfWidth,
      _beltTopRunBottom,
    );
    beltRun(
      'belt-top-right',
      cartX + _clampHalfWidth,
      _pulleyCentreX,
      _beltTopRunBottom,
    );

    // Target pointer on the front of the beam.
    if (targetX != null) {
      box(
        'target',
        WorldPoint(targetX - 0.006, _beamBottom - 0.01, _beamHalfDepth),
        WorldPoint(targetX + 0.006, _beamBottom + 0.04, _beamHalfDepth + 0.008),
        p.target,
      );
    }

    // 3D-printed gantry plate on four V-wheels, belt clamp, angle encoder at the pivot.
    box(
      'plate',
      WorldPoint(
        cartX - _cartHalfWidth,
        _cartPlateBottom,
        -_cartPlateHalfDepth,
      ),
      WorldPoint(
        cartX + _cartHalfWidth,
        _cartPlateBottom + _cartPlateThickness,
        _cartPlateHalfDepth,
      ),
      _dim(p.cart),
    );
    for (final (sideX, nameX) in [(-1.0, 'left'), (1.0, 'right')]) {
      for (final (sideZ, nameZ) in [(-1.0, 'back'), (1.0, 'front')]) {
        cylinder(
          'wheel-$nameX-$nameZ',
          WorldPoint(
            cartX + sideX * _wheelOffsetX,
            railTopHeightMeters + _wheelRadius,
            sideZ * _wheelOffsetZ,
          ),
          _wheelRadius,
          _wheelThickness,
          _dim(p.wheel),
          rim: true,
        );
      }
    }
    box(
      'clamp',
      WorldPoint(cartX - _clampHalfWidth, 0.4875, -0.006),
      WorldPoint(cartX + _clampHalfWidth, _cartPlateBottom, 0.006),
      _dim(p.stand),
    );
    box(
      'encoder-bracket',
      WorldPoint(cartX - 0.022, 0.474, _cartPlateHalfDepth),
      WorldPoint(
        cartX + 0.022,
        _cartPlateBottom + _cartPlateThickness,
        _encoderBack,
      ),
      _dim(p.stand),
    );
    cylinder(
      'encoder',
      WorldPoint(cartX, _cartPlateCentreY, (_encoderBack + _encoderFront) / 2),
      _encoderRadius,
      _encoderFront - _encoderBack,
      _dim(p.encoder),
      rim: true,
    );
    // Short shaft from the encoder body to the pivot hub.
    cylinder(
      'encoder-shaft',
      WorldPoint(cartX, _cartPlateCentreY, (_encoderFront + _hubBack) / 2),
      _encoderShaftRadius,
      _hubBack - _encoderFront,
      _dim(p.steel),
    );

    // Uniform aluminium rod (no tip disc). Its end sits inside the pivot hub, so the hub is
    // always painted after it.
    final pivot = WorldPoint(
      cartX,
      _cartPlateCentreY,
      pivotOffsetFromRailMeters,
    );
    final tip = WorldPoint(
      pivot.x + rodLengthMeters * math.sin(rodAngleRadians),
      pivot.y + rodLengthMeters * math.cos(rodAngleRadians),
      pivot.z,
    );
    const rodRadius = rodDiameterMeters / 2;
    strip(
      'rod',
      TwinBounds(
        WorldPoint(
          math.min(pivot.x, tip.x) - rodRadius,
          math.min(pivot.y, tip.y) - rodRadius,
          pivot.z - rodRadius,
        ),
        WorldPoint(
          math.max(pivot.x, tip.x) + rodRadius,
          math.max(pivot.y, tip.y) + rodRadius,
          pivot.z + rodRadius,
        ),
      ),
      pivot,
      tip,
      rodDiameterMeters,
      _dim(p.rod),
      minimumPixels: 3,
      outline: _dim(p.rodOutline),
      outlinePixels: p.rodOutlinePixels,
      cap: StrokeCap.round,
    );
    cylinder('hub', pivot, _hubRadius, _hubThickness, p.hub, drawAfter: 'rod');
  }
}

/// Smallest overlap of the two polygons (each widened by [margin] in total) along the edge
/// normals of [hull]; zero or less when one of them separates the polygons.
double _overlapDepth(List<Offset> hull, List<Offset> other, double margin) {
  var depth = double.infinity;
  for (var index = 0; index < hull.length; index++) {
    final edge = hull[(index + 1) % hull.length] - hull[index];
    final length = edge.distance;
    if (length < 1e-9) continue;
    final axes = [
      Offset(-edge.dy / length, edge.dx / length),
      if (hull.length == 2) edge / length,
    ];
    for (final axis in axes) {
      var minA = double.infinity;
      var maxA = -double.infinity;
      for (final point in hull) {
        final value = point.dx * axis.dx + point.dy * axis.dy;
        minA = math.min(minA, value);
        maxA = math.max(maxA, value);
      }
      var minB = double.infinity;
      var maxB = -double.infinity;
      for (final point in other) {
        final value = point.dx * axis.dx + point.dy * axis.dy;
        minB = math.min(minB, value);
        maxB = math.max(maxB, value);
      }
      depth = math.min(
        depth,
        math.min(maxA + margin - minB, maxB + margin - minA),
      );
      if (depth <= 0) return depth;
    }
  }
  return depth;
}

/// Convex hull of a point set (monotone chain), counter-clockwise on screen.
List<Offset> _convexHull(List<Offset> points) {
  final sorted = [
    ...points,
  ]..sort((a, b) => a.dx != b.dx ? a.dx.compareTo(b.dx) : a.dy.compareTo(b.dy));
  if (sorted.length < 3) return sorted;
  double cross(Offset o, Offset a, Offset b) =>
      (a.dx - o.dx) * (b.dy - o.dy) - (a.dy - o.dy) * (b.dx - o.dx);
  final lower = <Offset>[];
  for (final point in sorted) {
    while (lower.length >= 2 &&
        cross(lower[lower.length - 2], lower.last, point) <= 0) {
      lower.removeLast();
    }
    lower.add(point);
  }
  final upper = <Offset>[];
  for (final point in sorted.reversed) {
    while (upper.length >= 2 &&
        cross(upper[upper.length - 2], upper.last, point) <= 0) {
      upper.removeLast();
    }
    upper.add(point);
  }
  return [...lower..removeLast(), ...upper..removeLast()];
}

/// Which of two disjoint parts is painted first: -1 for [a], 1 for [b], 0 when it does not
/// matter. An axis-aligned plane between them puts the part on the camera's side in front.
/// When two planes give different answers, or the camera lies between the parts along a
/// separating axis, no ray from the camera can meet both parts, so they never overlap on
/// screen and need no order (forcing one could close a cycle).
int _separate(TwinBounds a, TwinBounds b, WorldPoint camera) {
  const touching = 1e-6;
  var result = 0;
  for (var axis = 0; axis < 3; axis++) {
    final eye = switch (axis) {
      0 => camera.x,
      1 => camera.y,
      _ => camera.z,
    };
    final double low;
    final double high;
    final int nearIfAbove;
    if (a.maxOn(axis) <= b.minOn(axis) + touching) {
      (low, high, nearIfAbove) = (a.maxOn(axis), b.minOn(axis), -1);
    } else if (b.maxOn(axis) <= a.minOn(axis) + touching) {
      (low, high, nearIfAbove) = (b.maxOn(axis), a.minOn(axis), 1);
    } else {
      continue;
    }
    // The camera between the two slabs, or on the plane where they touch (dragging the view
    // down to the rail passes between the belt and the plate): rays to one part head away
    // from the other, so no ray meets both. An order here would be arbitrary, and in a cycle
    // it could push out a real one.
    if (eye >= low && eye <= high) return 0;
    final verdict = eye > high ? nearIfAbove : -nearIfAbove;
    if (result != 0 && verdict != result) return 0;
    result = verdict;
  }
  return result;
}

class _Edge {
  _Edge(this.first, this.second, this.weight);

  final int first;
  final int second;
  final double weight;
  bool removed = false;
}

/// Paint order: a topological sort of the "is behind" relation between parts that overlap on
/// screen; among parts that are free to go, the farthest goes first.
List<TwinSceneObject> _orderObjects(
  List<TwinSceneObject> objects,
  WorldPoint camera,
) {
  final count = objects.length;
  final later = List.generate(count, (_) => <_Edge>[]);
  final earlier = List.generate(count, (_) => <_Edge>[]);
  final waiting = List.filled(count, 0);
  void addEdge(int first, int second, double weight) {
    final edge = _Edge(first, second, weight);
    later[first].add(edge);
    earlier[second].add(edge);
    waiting[second]++;
  }

  for (var i = 0; i < count; i++) {
    final a = objects[i];
    for (var j = i + 1; j < count; j++) {
      final b = objects[j];
      if (a.drawAfter == b.id) {
        addEdge(j, i, double.infinity);
        continue;
      }
      if (b.drawAfter == a.id) {
        addEdge(i, j, double.infinity);
        continue;
      }
      final overlap = a.screenOverlap(b);
      if (overlap <= 0) continue;
      final order = _separate(a.bounds, b.bounds, camera);
      if (order < 0) {
        addEdge(i, j, overlap);
      } else if (order > 0) {
        addEdge(j, i, overlap);
      }
    }
  }
  final placed = List.filled(count, false);
  final result = <TwinSceneObject>[];
  while (result.length < count) {
    var next = -1;
    for (var k = 0; k < count; k++) {
      if (placed[k] || waiting[k] > 0) continue;
      if (next < 0 || objects[k].depth > objects[next].depth) next = k;
    }
    if (next < 0) {
      // Every remaining part waits for another one: there is a cycle. Cycles run through
      // pairs whose footprints barely overlap (parts that touch), so drop the shallowest
      // edge of the cycle and carry on.
      _breakCycle(count, placed, earlier, waiting);
      continue;
    }
    placed[next] = true;
    result.add(objects[next]);
    for (final edge in later[next]) {
      if (!edge.removed) waiting[edge.second]--;
    }
  }
  return result;
}

void _breakCycle(
  int count,
  List<bool> placed,
  List<List<_Edge>> earlier,
  List<int> waiting,
) {
  // Walk back through waiting edges from any remaining part until a part repeats.
  var node = placed.indexOf(false);
  final seenAt = <int, int>{};
  final path = <_Edge>[];
  while (!seenAt.containsKey(node)) {
    seenAt[node] = path.length;
    final edge = earlier[node].firstWhere(
      (edge) => !edge.removed && !placed[edge.first],
    );
    path.add(edge);
    node = edge.first;
  }
  final cycle = path.sublist(seenAt[node]!);
  var lightest = cycle.first;
  for (final edge in cycle) {
    if (edge.weight < lightest.weight) lightest = edge;
  }
  lightest.removed = true;
  waiting[lightest.second]--;
}
