This is the RAG_Implementation for the Major Project for Intelligent Robotics.

How to install/run:

SETUP/INSTALL
1) Setup Venv
	python3 -m venv .venv
	source .venv/bin/activate
	python -m pip install --upgrade pip
2) pip install sentence-transformers numpy requests
	python -m pip install sentence-transformers numpy requests
3) Install Ollama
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
4) Start ollama server (first terminal)
	ollama serve
5) Run llama3.2 model (second terminal)
	ollama pull llama3.2:3b

RUN INDEPENDENT (third terminal)
5) python main.py 
RUN AS ROS NODE (terminal after robot-setup.sh, sourcing install and venv)
python -m nlp_pckg.main 
(run above from src/nlp_pckg)


NOTE (TEST, NOT VALIDATED.):
Besides the ollama installation, the dependencies might be installed using setup_rag_libraries.sh, and the launch file should take care of startup
Using launch file:
colcon build --symlink-install
source install/setup.bash
ros2 launch nlp_pckg rag.launch.py \
    venv:="$HOME/MP_ws/src/nlp_pckg/.venv"


If you wish to add more general context, update the context/general_context.txt file, run build_index.py, then re-launch the package