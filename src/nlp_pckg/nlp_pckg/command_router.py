from pathlib import Path
from sentence_transformers import SentenceTransformer
import numpy as np
import json
import re
MODEL_NAME = "all-MiniLM-L6-v2"


class CommandRouter:
    def __init__(self):
        BASE_DIR = Path(__file__).resolve().parent
        self.model = SentenceTransformer(MODEL_NAME)
        self.command_arr = None
        self.k = 1 #we are only interested in the top result
        self.threshold = 0.65 #confidence threshold to validate command or send off to question
        with open(BASE_DIR / "commands.json", "r", encoding="utf-8") as file:
            self.command_arr = json.load(file)
        self.examples = []
        self.command_ids = []
        for entry in self.command_arr:
            for example in entry["examples"]:
                self.examples.append(example)
                self.command_ids.append(entry["id"])
        #embed meaning for command retrieval
        self.embeddings = self.model.encode(
            self.examples,
            normalize_embeddings=True
        )
        #print(self.examples)
        #print(self.command_ids)
        #print(self.embeddings.shape)
        #assert len(self.examples) == len(self.command_ids)
        #assert len(self.examples) == self.embeddings.shape[0]

    def match_command(self, question: str) -> dict:
        embedded_question = self.model.encode(
            question,
            normalize_embeddings=True,
        )
        similarities = self.embeddings @ embedded_question

        #now, we take the top scores and retrieve the associated chunks from the JSON
        max_index = np.argmax(similarities) #Take index of max value

        #retrieve the chunks and vectors at each index
        results = []
        #Semantic meaning does not correlate to question vs command differentiation. So we made a large question class with general questions
        results.append({
                "command": self.command_ids[max_index],
                "index": int(max_index),
                "examples": self.examples[max_index],
                "score": float(similarities[max_index])
        })
        if(results[0]["score"] < 0.65):
                   results[0]["command"] = "maybe_question"
        normalized_question = question.casefold().replace("'", "").replace("\u2019", "")
        if re.search(r"\b(?:no|not|never|without|cannot|cant|dont|wont|"
                     r"shouldnt|wouldnt|couldnt|isnt|arent)\b", normalized_question):
            results[0]["command"] = "negated_request"
        return results
if __name__ == "__main__":
    router = CommandRouter()

    while True:
        question = input("Enter command or question: ")

        if question.lower() == "quit":
            break
        result = router.match_command(question)
        print(result)