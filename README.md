### OLLAMA SETUP (ON SECOND LAB COMPUTER)
1) Install Ollama
	3.1) For Python
	pip install ollama
	3.2) Install Ollama proper
	cd ~
	curl -fL https://ollama.com/download/ollama-linux amd64.tar.zst -o ollama-linux-amd64.tar.zst
	3.3) Extract
	mkdir -p ~/ollama
tar --zstd -xf ollama-linux-amd64.tar.zst -C ~/ollama
	3.4) Add Ollama to path
	echo 'export PATH="$HOME/ollama/bin:$PATH"' >> ~/.bashrc
	3.5) Verify installation
	ollama --version
2) Start ollama server (first terminal) (We fixed the IP for the specific computer, you would need to change the IP in llama_interface.py aswell)
	OLLAMA_HOST = 10.194.16.33:11434 ~/ollama/bin/ollama serve
3) Run llama3.2 model (second terminal)
	ollama pull llama3.2:3b

### Launch (ON MAIN LAB COMPUTER)

~/Major_Project_Branch/setup_robot.sh

Then enter robot name
wait for setup and then set 2D Pose Estimate

