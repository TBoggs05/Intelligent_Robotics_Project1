# Before running this, ensure that build_index.py is run
# and the chunks and semantic embeddings are produced.

from nlp_pckg.retrieval import SemanticRetriever
from nlp_pckg.construct_prompt import build_prompt
from nlp_pckg.llama_interface import generate_response
from nlp_pckg.command_router import CommandRouter
import json
from pathlib import Path
# ROS imports
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

BASE_DIR = Path(__file__).resolve().parent

class RAGNode(Node):

    def __init__(self):
        super().__init__("rag_node")
        
        self.command_publisher = self.create_publisher(
            String,
            "/robot_command",
            10
        )

        self.context_subscriber = self.create_subscription(
            String,
            "/interpreted_context",
            self.context_callback,
            1, #only keep latest context message
        )

        self.get_logger().info("RAG node initialized.")
        self.robot_context = None

    def publish_command(self, command):
        msg = String()
        msg.data = command
        self.command_publisher.publish(msg)

    def context_callback(self, msg):
        try:
            self.robot_context = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error("Invalid JSON context received")


def main(args=None):
    rclpy.init(args=args)
    node = RAGNode()

    try:
        retriever = SemanticRetriever(k=3)
        command_handler = CommandRouter()

        # Grab robot context
        with open(BASE_DIR / "robot_context.json", "r", encoding="utf-8") as file:
            robot_context = json.load(file)

        conversation_history = []

        while rclpy.ok():
            question = input(
                "ask your question/command to the robot, or type quit\n"
            )

            if question == "quit":
                break

            print(question)

            # Determine the intent of the user request
            results = command_handler.match_command(question)[0]

            # QUESTION ANSWERING PIPELINE
            if results["command"] in (
                "question",
                "maybe_question",
                "negated_request"
            ):

                 # Process the latest available robot context
                rclpy.spin_once(node, timeout_sec=0.1)

                results = retriever.retrieve_context(question)

                general_context = "\n\n".join(
                    result["chunk"] for result in results
                )

                local_context = json.dumps(node.robot_context, indent=2)

                prompt = build_prompt(
                    question,
                    local_context,
                    general_context,
                    conversation_history
                )
               #generate_response(prompt) #debugging with streaming
                print(local_context)
                answer = generate_response(prompt)
                #print(answer) #now printed in interface

                conversation_history.append({
                    "question": question,
                    "answer": answer,
                 })

                conversation_history = conversation_history[-5:]

            # COMMAND PIPELINE
            else:
                command = results["command"]

                print(f"Detected command: {command}")
                print(f"Similarity: {results['score']:.4f}")

                # Publish command through ROS
                node.publish_command(command)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()