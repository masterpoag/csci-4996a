class_name RowClearPacket extends PacketInfo

var row: int

static func create(row_number: int) -> RowClearPacket:
	var info: RowClearPacket = RowClearPacket.new()
	info.packet_type = PACKET_TYPE.ROW_CLEAR
	info.flag = ENetPacketPeer.FLAG_RELIABLE
	info.row = row_number
	return info

static func create_from_data(data: PackedByteArray) -> RowClearPacket:
	var info: RowClearPacket = RowClearPacket.new()
	info.decode(data)
	return info

func encode() -> PackedByteArray:
	var data: PackedByteArray = super.encode()
	data.resize(2)
	data.encode_u8(1, row)
	return data

func decode(data: PackedByteArray) -> void:
	super.decode(data)
	row = data.decode_u8(1)