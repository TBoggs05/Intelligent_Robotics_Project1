#call this script to install necessary dependencies
#!/bin/bash
#Be sure to do the Ollama installation in the nlp_pckg/nlp_pckg/README.txt file 
set -e

cd "$(dirname "$0")"

# Create the virtual environment
python3 -m venv --system-site-packages .venv

# Install dependencies
source .venv/bin/activate

python -m pip install --upgrade pip

python -m pip install \
    sentence-transformers \
    numpy \
    requests \
    ollama

echo "RAG Python environment installed."