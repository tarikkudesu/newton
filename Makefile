MODELS := models/chessboard.glb models/wood.glb models/pig.glb models/trebuchet.glb models/bird.glb

run: $(MODELS)
	cargo run --bin newton

clean:
	cargo clean

.PHONY: run clean
