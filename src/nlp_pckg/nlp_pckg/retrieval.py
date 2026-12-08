from pathlib import Path
from sentence_transformers import SentenceTransformer
import numpy as np
import json

MODEL_NAME = "all-MiniLM-L6-v2"

class SemanticRetriever:
    def __init__(self, k:int):
        BASE_DIR = Path(__file__).resolve().parent
        self.model = SentenceTransformer(MODEL_NAME)
        with open(BASE_DIR / "chunks.json",
            "r",
            encoding="utf-8"
        ) as file:
            self.chunks= json.load(file)
        self.embeddings = np.load(BASE_DIR / "embeddings.npy", allow_pickle=True)
        self.k = k


    def retrieve_context(self, question: str):
        #embed the prompt
        prompt_embedding = self.model.encode(
            question,
            normalize_embeddings=True
        )
        
        #Now, we have (n,384) context vector matrix, and this embedding is a 384 dim single vector. (Mult is valid!)
        #use the dot product to find the similarity between the prompt and the vectors
        similarity_values =  self.embeddings @ prompt_embedding

        #now, we take the top scores and retrieve the associated chunks from the JSON
        sorted_indices = np.argsort(similarity_values) #gives sorted indexes. Take last k.
        top_k = sorted_indices[sorted_indices.size - self.k: sorted_indices.size]
        top_k = top_k[::-1] #reverse to have highest value first

        #retrieve the chunks and vectors at each index
        results = []
        for i in top_k:
            results.append({
                "index": int(i),
                "chunk": self.chunks[i],
                "score": float(similarity_values[i])
            })

        return results

def tester():
    retriever = SemanticRetriever(3) #take top 3 results
    question = input("Ask the question.\n")
    print(retriever.retrieve_context(question))
    

#tester()