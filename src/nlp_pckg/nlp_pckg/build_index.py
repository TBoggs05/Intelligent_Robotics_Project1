#Generate Index for General Context File
#Index -> embedding matrix where each vector is a meaning
#Chunk context file, embedd each chunk as a semantic vector. Store and map vectors with chunks
#A separate script can retrieve these vectors and recover the context chunk based on nearest vector value search
#against the question meaning.

from pathlib import Path
from sentence_transformers import SentenceTransformer
import numpy as np
import json

BASE_DIR = Path(__file__).resolve().parent
CONTEXT_PATH = BASE_DIR / "context/general_context.txt"
MODEL_NAME = "all-MiniLM-L6-v2"

model = SentenceTransformer(MODEL_NAME)


def chunk_text(text: str) -> list[str]:
   text.strip()
   chunks = text.split("\n\n")
  # print(chunks)
   return chunks

def check_chunk_sizes(chunks: list[str]) -> bool:
    for chunk in chunks:
        tokens = model.tokenizer.encode(chunk, truncation=False)
        print(len(tokens))
        if(len(tokens) > model.max_seq_length):
            print(f"TOO LARGE, LARGER THAN {model.max_seq_length}")
            return False
    return True

#Generate embedding matrix with (n,384) dim vectors
def gen_embeddings(chunks: list[str]):
    embeddings = model.encode(
        chunks,
        normalize_embeddings=True   #vectors get length 1 for uniformity
    )
    return embeddings

def main():
    context_file = open(CONTEXT_PATH)
    context_string = context_file.read()
    context_arr = chunk_text(context_string)
    pass_size = check_chunk_sizes(context_arr)
    if(pass_size):
       embeddings = gen_embeddings(context_arr)
       np.save(BASE_DIR / "embeddings.npy", embeddings) #save vectors
       with open(BASE_DIR / "chunks.json", "w") as f:
        json.dump(context_arr, f) #save meaning chunks
    context_file.close()

main()