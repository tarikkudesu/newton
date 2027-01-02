MODELS := models/chessboard.glb models/wood.glb models/pig.glb models/trebuchet.glb models/bird.glb

all: run

run: $(MODELS)
	@cargo run --release

clean:
	@cargo clean

.PHONY: run clean
