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

RECENT CONVERSATION (UP TO LAST 5 QUESTIONS)
{memory}

CURRENT ROBOT CONTEXT:
{robot_context}

RETRIEVED GENERAL CONTEXT:
{retrieved_context}

USER QUESTION:
{question}
"""
    return prompt
