extends Node

signal handle_player_position(peer_id: int, player_position: PositionPacket)
signal handle_shared_row_clear(row: int)

var peer_ids: Array[int]
const ROW_COUNT: int = 20
var local_game_active: bool = false
var local_row_state := PackedByteArray()
var peer_row_states: Dictionary[int, PackedByteArray] = {}

func _ready() -> void:
	NetworkHandler.on_peer_connection.connect(on_peer_connected)
	NetworkHandler.on_peer_disconnected.connect(on_peer_disconnected)
	NetworkHandler.on_server_packet.connect(on_server_packet)

func on_peer_connected(peer_id: int) -> void:
	peer_ids.append(peer_id)
	peer_row_states[peer_id] = empty_row_state()
	var peer: ENetPacketPeer = NetworkHandler.client_peers[peer_id]
	IDAssignment.create(peer_id, peer_ids).send(peer)
	for other_peer_id in peer_ids:
		if other_peer_id == peer_id: continue
		IDAssignment.create(peer_id, []).send(NetworkHandler.client_peers[other_peer_id])

func on_peer_disconnected(peer_id: int) -> void:
	peer_ids.erase(peer_id)
	peer_row_states.erase(peer_id)

func on_server_packet(peer_id: int, data: PackedByteArray) -> void:
	var packet_type: int = data.decode_u8(0)
	match packet_type:
		PacketInfo.PACKET_TYPE.POSITION:
			handle_player_position.emit(peer_id, PositionPacket.create_from_data(data))
		PacketInfo.PACKET_TYPE.ROW_STATE:
			peer_row_states[peer_id] = RowStatePacket.create_from_data(data).completed_rows
			check_shared_rows()
		_:
			push_error("Packet type with index ", data[0]," unhandled!")

func register_local_game() -> void:
	local_game_active = true
	local_row_state = empty_row_state()

func submit_local_row_state(rows: PackedByteArray) -> void:
	local_row_state = rows
	check_shared_rows()

func empty_row_state() -> PackedByteArray:
	var rows := PackedByteArray()
	rows.resize(ROW_COUNT)
	return rows

func check_shared_rows() -> void:
	var participant_count: int = peer_ids.size()
	if local_game_active:
		participant_count += 1
	if participant_count == 0:
		return

	for row in range(ROW_COUNT):
		var everyone_completed := local_game_active and local_row_state[row] == 1
		for peer_id in peer_ids:
			var peer_rows: PackedByteArray = peer_row_states.get(peer_id, empty_row_state())
			everyone_completed = everyone_completed and peer_rows[row] == 1
		if everyone_completed:
			for peer_id in peer_ids:
				var peer_rows: PackedByteArray = peer_row_states[peer_id]
				peer_rows[row] = 0
				peer_row_states[peer_id] = peer_rows
			local_row_state[row] = 0
			RowClearPacket.create(row + 1).broadcast(NetworkHandler.connection)
			handle_shared_row_clear.emit(row + 1)
