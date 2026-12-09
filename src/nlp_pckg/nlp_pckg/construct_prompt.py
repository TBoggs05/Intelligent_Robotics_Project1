#Use the retrieved context and robot context
#in a structured prompt format.
#We aim to reduce the change of hallucination
#and improve overall accuracy and safety of the system 
#through the structuring techniques.
from datetime import date



#SYSTEM INSTRUCTIONS AND RULES IS NOW PASSED SEPARATELY WITH THE SYSTEM PARAMETER IN THE MODEL INTERFACE
def build_prompt(question: str, robot_context: dict, retrieved_context: list[dict], memory: list[dict]) -> str:
    current_date = date.today().isoformat()
    prompt = f"""
f"CURRENT DATE: {current_date}"

CONVERSATION HISTORY (HISTORICAL, NOT PRESENT INFORMATINO)
{memory}

RETRIEVED GENERAL CONTEXT:
{retrieved_context}

CURRENT ROBOT CONTEXT (LATEST SENSOR OBSERVATIONS):
{robot_context}


USER QUESTION:
{question}

Answer user questions about location, surroundings, and state using latest sensor observations, NOT historical conversation or general context.
"""
    return prompt
