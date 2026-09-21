extends TileMap

#tetrominoes
var i_0 := [Vector2i(0, 1), Vector2i(1, 1), Vector2i(2, 1), Vector2i(3, 1)]
var i_90 := [Vector2i(2, 0), Vector2i(2, 1), Vector2i(2, 2), Vector2i(2, 3)]
var i_180 := [Vector2i(0, 2), Vector2i(1, 2), Vector2i(2, 2), Vector2i(3, 2)]
var i_270 := [Vector2i(1, 0), Vector2i(1, 1), Vector2i(1, 2), Vector2i(1, 3)]
var i := [i_0, i_90, i_180, i_270]

var t_0 := [Vector2i(1, 0), Vector2i(0, 1), Vector2i(1, 1), Vector2i(2, 1)]
var t_90 := [Vector2i(1, 0), Vector2i(1, 1), Vector2i(2, 1), Vector2i(1, 2)]
var t_180 := [Vector2i(0, 1), Vector2i(1, 1), Vector2i(2, 1), Vector2i(1, 2)]
var t_270 := [Vector2i(1, 0), Vector2i(0, 1), Vector2i(1, 1), Vector2i(1, 2)]
var t := [t_0, t_90, t_180, t_270]

var o_0 := [Vector2i(0, 0), Vector2i(1, 0), Vector2i(0, 1), Vector2i(1, 1)]
var o_90 := [Vector2i(0, 0), Vector2i(1, 0), Vector2i(0, 1), Vector2i(1, 1)]
var o_180 := [Vector2i(0, 0), Vector2i(1, 0), Vector2i(0, 1), Vector2i(1, 1)]
var o_270 := [Vector2i(0, 0), Vector2i(1, 0), Vector2i(0, 1), Vector2i(1, 1)]
var o := [o_0, o_90, o_180, o_270]

var z_0 := [Vector2i(0, 0), Vector2i(1, 0), Vector2i(1, 1), Vector2i(2, 1)]
var z_90 := [Vector2i(2, 0), Vector2i(1, 1), Vector2i(2, 1), Vector2i(1, 2)]
var z_180 := [Vector2i(0, 1), Vector2i(1, 1), Vector2i(1, 2), Vector2i(2, 2)]
var z_270 := [Vector2i(1, 0), Vector2i(0, 1), Vector2i(1, 1), Vector2i(0, 2)]
var z := [z_0, z_90, z_180, z_270]

var s_0 := [Vector2i(1, 0), Vector2i(2, 0), Vector2i(0, 1), Vector2i(1, 1)]
var s_90 := [Vector2i(1, 0), Vector2i(1, 1), Vector2i(2, 1), Vector2i(2, 2)]
var s_180 := [Vector2i(1, 1), Vector2i(2, 1), Vector2i(0, 2), Vector2i(1, 2)]
var s_270 := [Vector2i(0, 0), Vector2i(0, 1), Vector2i(1, 1), Vector2i(1, 2)]
var s := [s_0, s_90, s_180, s_270]

var l_0 := [Vector2i(2, 0), Vector2i(0, 1), Vector2i(1, 1), Vector2i(2, 1)]
var l_90 := [Vector2i(1, 0), Vector2i(1, 1), Vector2i(1, 2), Vector2i(2, 2)]
var l_180 := [Vector2i(0, 1), Vector2i(1, 1), Vector2i(2, 1), Vector2i(0, 2)]
var l_270 := [Vector2i(0, 0), Vector2i(1, 0), Vector2i(1, 1), Vector2i(1, 2)]
var l := [l_0, l_90, l_180, l_270]

var j_0 := [Vector2i(0, 0), Vector2i(0, 1), Vector2i(1, 1), Vector2i(2, 1)]
var j_90 := [Vector2i(1, 0), Vector2i(2, 0), Vector2i(1, 1), Vector2i(1, 2)]
var j_180 := [Vector2i(0, 1), Vector2i(1, 1), Vector2i(2, 1), Vector2i(2, 2)]
var j_270 := [Vector2i(1, 0), Vector2i(1, 1), Vector2i(0, 2), Vector2i(1, 2)]
var j := [j_0, j_90, j_180, j_270]

var shapes := [i, t, o, z, s, l, j]
var shapes_full := shapes.duplicate()

#grid variables
const COLS : int = 10
const ROWS : int = 20

#movement variables
const directions := [Vector2i.LEFT, Vector2i.RIGHT, Vector2i.DOWN]
var steps : Array
const steps_req : int = 50
const start_pos := Vector2i(5, 1)
var cur_pos : Vector2i
var speed : float
const ACCEL : float = 0.25
@export_range(0.0, 5.0, 0.05) var next_piece_spawn_delay: float = 1.00
var piece_transition_pending: bool = false
var piece_transition_id: int = 0

#game piece variables
var piece_type
var next_piece_type
var rotation_index : int = 0
var active_piece : Array

#game variables
var score : int
const REWARD : int = 100
var game_running : bool
var network_game: bool = false

#tilemap variables
var tile_id : int = 1
var piece_atlas : Vector2i
var next_piece_atlas : Vector2i

#layer variables
var board_layer : int = 0
var active_layer : int = 1

#effect variables
var drop_tween: Tween
var original_scale : Vector2

# Called when the node enters the scene tree for the first time.
func _ready():
	network_game = NetworkHandler.is_server or NetworkHandler.server_peer != null
	if NetworkHandler.is_server:
		ServerNetworkGlobal.handle_shared_row_clear.connect(_on_shared_row_clear)
		ServerNetworkGlobal.register_local_game()
	elif NetworkHandler.server_peer != null:
		ClientNetworkGlobal.handle_shared_row_clear.connect(_on_shared_row_clear)
	new_game()
	$HUD.get_node("StartButton").pressed.connect(new_game)

func _exit_tree():
	if NetworkHandler.is_server and ServerNetworkGlobal.handle_shared_row_clear.is_connected(_on_shared_row_clear):
		ServerNetworkGlobal.handle_shared_row_clear.disconnect(_on_shared_row_clear)
	elif ClientNetworkGlobal.handle_shared_row_clear.is_connected(_on_shared_row_clear):
		ClientNetworkGlobal.handle_shared_row_clear.disconnect(_on_shared_row_clear)

func new_game():
	print("test")
	#reset variables
	piece_transition_id += 1
	piece_transition_pending = false
	score = 0
	speed = 0.5
	game_running = true
	steps = [0, 0, 0] #0:left, 1:right, 2:down
	$HUD.get_node("GameOverLabel").hide()
	#clear everything
	clear_piece()
	clear_board()
	clear_panel()
	piece_type = pick_piece()
	print(piece_type[0])
	piece_atlas = Vector2i(shapes_full.find(piece_type), 0)
	next_piece_type = pick_piece()
	next_piece_atlas = Vector2i(shapes_full.find(next_piece_type), 0)
	create_piece()
	if network_game:
		send_row_state()

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta):
	if game_running:
		if Input.is_action_just_pressed("ui_up"):
			rotate_piece()

		if Input.is_action_pressed("ui_left"):
			steps[0] += 5
		elif Input.is_action_pressed("ui_right"):
			steps[1] += 5
		elif Input.is_action_pressed("ui_down"):
			steps[2] += 5
		
		#apply downward movement every frame
		steps[2] += speed
		#move the piece
		for i in range(steps.size()):
			if steps[i] > steps_req:
				move_piece(directions[i])
				steps[i] = 0

func pick_piece():
	var piece
	if not shapes.is_empty():
		shapes.shuffle()
		piece = shapes.pop_front()
	else:
		shapes = shapes_full.duplicate()
		shapes.shuffle()
		piece = shapes.pop_front()
	return piece

func create_piece():
	#reset variables
	steps = [0, 0, 0] #0:left, 1:right, 2:down
	cur_pos = start_pos
	active_piece = piece_type[rotation_index]
	draw_piece(active_piece, cur_pos, piece_atlas)
	#show next piece
	draw_piece(next_piece_type[0], Vector2i(15, 6), next_piece_atlas)

func clear_piece():
	for i in active_piece:
		erase_cell(active_layer, cur_pos + i)

func draw_piece(piece, pos, atlas):
	for i in piece:
		set_cell(active_layer, pos + i, tile_id, atlas)

func rotate_piece():
	if can_rotate():
		clear_piece()
		rotation_index = (rotation_index + 1) % 4
		active_piece = piece_type[rotation_index]
		draw_piece(active_piece, cur_pos, piece_atlas)

func move_piece(dir):
	if piece_transition_pending:
		return

	if can_move(dir):
		clear_piece()
		cur_pos += dir
		draw_piece(active_piece, cur_pos, piece_atlas)
	else:
		if dir == Vector2i.DOWN:
			#check if player is actively pressing down
			var player_pressed_down = Input.is_action_pressed("ui_down")
			land_piece(player_pressed_down)
			check_rows()
			piece_type = next_piece_type
			piece_atlas = next_piece_atlas
			next_piece_type = pick_piece()
			next_piece_atlas = Vector2i(shapes_full.find(next_piece_type), 0)
			piece_transition_pending = true
			var transition_id := piece_transition_id
			await get_tree().create_timer(next_piece_spawn_delay).timeout
			if transition_id != piece_transition_id:
				return
			piece_transition_pending = false
			clear_panel()
			create_piece()
			check_game_over()

func can_move(dir):
	#check if there is space to move
	var cm = true
	for i in active_piece:
		if not is_free(i + cur_pos + dir):
			cm = false
	return cm

func can_rotate():
	var cr = true
	var temp_rotation_index = (rotation_index + 1) % 4
	for i in piece_type[temp_rotation_index]:
		if not is_free(i + cur_pos):
			cr = false
	return cr

func is_free(pos):
	return get_cell_source_id(board_layer, pos) == -1

func land_piece(with_effect: bool = false):
	#remove each segment from the active layer and move to board layer
	for i in active_piece:
		erase_cell(active_layer, cur_pos + i)
		set_cell(board_layer, cur_pos + i, tile_id, piece_atlas)
	#play drop effect only if player forced it down
	if with_effect:
		play_drop_effect()

func clear_panel():
	for i in range(14, 19):
		for j in range(5, 9):
			erase_cell(active_layer, Vector2i(i, j))

func check_rows():
	if network_game:
		send_row_state()
		return

	var row : int = ROWS
	var rows_cleared : int = 0
	while row > 0:
		var count = 0
		for i in range(COLS):
			if not is_free(Vector2i(i + 1, row)):
				count += 1
		#if row is full then erase it
		if count == COLS:
			shift_rows(row)
			rows_cleared += 1
			score += REWARD
			$HUD.get_node("ScoreLabel").text = "SCORE: " + str(score)
			speed += ACCEL
		else:
			row -= 1
	
	#check if tetris was achieved
	if rows_cleared == 4:
		play_tetris_effect()

func send_row_state() -> void:
	var completed_rows := PackedByteArray()
	completed_rows.resize(ROWS)
	for row in range(ROWS):
		var count := 0
		for column in range(COLS):
			if not is_free(Vector2i(column + 1, row + 1)):
				count += 1
		completed_rows[row] = 1 if count == COLS else 0

	if NetworkHandler.is_server:
		ServerNetworkGlobal.submit_local_row_state(completed_rows)
	else:
		RowStatePacket.create(completed_rows).send(NetworkHandler.server_peer)

func _on_shared_row_clear(row: int) -> void:
	if not game_running:
		return
	shift_rows(row)
	score += REWARD
	$HUD.get_node("ScoreLabel").text = "SCORE: " + str(score)
	speed += ACCEL
	send_row_state()

func shift_rows(row):
	var atlas
	for i in range(row, 1, -1):
		for j in range(COLS):
			atlas = get_cell_atlas_coords(board_layer, Vector2i(j + 1, i - 1))
			if atlas == Vector2i(-1, -1):
				erase_cell(board_layer, Vector2i(j + 1, i))
			else:
				set_cell(board_layer, Vector2i(j + 1, i), tile_id, atlas)

func clear_board():
	for i in range(ROWS):
		for j in range(COLS):
			erase_cell(board_layer, Vector2i(j + 1, i + 1))

func check_game_over():
	for i in active_piece:
		if not is_free(i + cur_pos):
			land_piece()
			$HUD.get_node("GameOverLabel").show()
			game_running = false

func play_drop_effect():
	#kill existing tween if any
	if drop_tween:
		drop_tween.kill()
	
	original_scale = scale
	#create impact effect with scale bounce
	drop_tween = create_tween()
	drop_tween.set_trans(Tween.TRANS_BOUNCE)
	drop_tween.set_ease(Tween.EASE_OUT)
	#quick scale up on impact, then bounce back to normal
	drop_tween.tween_callback(func(): scale = original_scale * 1.01)
	drop_tween.tween_property(self, "scale", original_scale, 0.2)
	#shake effect in parallel
	drop_tween.parallel()
	var shake_tween = create_tween()
	shake_tween.set_trans(Tween.TRANS_SINE)
	for i in range(4):
		var offset = Vector2(randf_range(-3, 3), randf_range(-2, 2))
		shake_tween.tween_property(self, "position", position + offset, 0.04)
	shake_tween.tween_property(self, "position", position, 0.05)

func play_tetris_effect():
	#kill existing tween if any
	if drop_tween:
		drop_tween.kill()
	
	#cycle through rainbow colors on the tilemap
	drop_tween = create_tween()
	drop_tween.set_trans(Tween.TRANS_SINE)
	
	var rainbow_colors = [
		Color.RED,
		Color.YELLOW,
		Color.GREEN,
		Color.CYAN,
		Color.BLUE,
		Color.MAGENTA,
		Color.WHITE
	]
	
	#tween through each color
	for color in rainbow_colors:
		drop_tween.tween_property(self, "modulate", color, 0.1)
	
	#return to normal white
	drop_tween.tween_property(self, "modulate", Color.WHITE, 0.1)
