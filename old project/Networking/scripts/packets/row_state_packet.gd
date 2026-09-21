class_name RowStatePacket extends PacketInfo

var completed_rows: PackedByteArray

static func create(rows: PackedByteArray) -> RowStatePacket:
	var info: RowStatePacket = RowStatePacket.new()
	info.packet_type = PACKET_TYPE.ROW_STATE
	info.flag = ENetPacketPeer.FLAG_RELIABLE
	info.completed_rows = rows
	return info

static func create_from_data(data: PackedByteArray) -> RowStatePacket:
	var info: RowStatePacket = RowStatePacket.new()
	info.decode(data)
	return info

func encode() -> PackedByteArray:
	var data: PackedByteArray = super.encode()
	data.resize(1 + completed_rows.size())
	for row in completed_rows.size():
		data.encode_u8(1 + row, completed_rows[row])
	return data

func decode(data: PackedByteArray) -> void:
	super.decode(data)
	completed_rows.clear()
	for index in range(1, data.size()):
		completed_rows.append(data.decode_u8(index))