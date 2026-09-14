extends Control


func _on_server_pressed() -> void:
	self.hide()
	NetworkHandler.start_server()


func _on_client_pressed() -> void:
	NetworkHandler.start_client()
	self.hide()

func _on_quit_pressed() -> void:
	get_tree().quit()



func _on_tetris_pressed() -> void:
	get_tree().change_scene_to_file("res://Games/Tetris/Scenes/Tetris.tscn")
	
