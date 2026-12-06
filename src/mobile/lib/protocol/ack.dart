/// Device answer to one command, carrying the same `id`.
class Ack {
  const Ack({required this.id, required this.accepted, this.reason});

  final int id;
  final bool accepted;
  final String? reason;
}
