# Before running this, ensure that build_index.py is run
# and the chunks and semantic embeddings are produced.

from nlp_pckg.retrieval import SemanticRetriever
from nlp_pckg.construct_prompt import build_prompt
from nlp_pckg.llama_interface import generate_response
from nlp_pckg.command_router import CommandRouter
import json
from pathlib import Path
from threading import Event, Thread
import time
import uuid
# ROS imports
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

BASE_DIR = Path(__file__).resolve().parent
TOUR_COMMANDS = {
    "start_tour": "give tour",
    "continue_tour": "continue tour",
    "navigate_bathroom": "go Bathroom",
    "navigate_library": "go Youngblood_Energy_Library",
    "navigate_lounge": "go ConocoPhilips_Student_Lounge",
    "navigate_hougen": "go Dr_Hougens_office",
    "stop": "cancel",
}
DESTINATION_NAMES = {
    "Bathroom": "Bathroom",
    "Youngblood_Energy_Library": "Youngblood Energy Library",
    "ConocoPhilips_Student_Lounge": "ConocoPhilips Student Lounge",
    "Dr_Hougens_office": "Dr. Hougen's office",
}

class RAGNode(Node):

    def __init__(self):
        super().__init__("rag_node")
        
        self.command_publisher = self.create_publisher(
            String,
            "/tour/command",
            10
        )

        self.context_subscriber = self.create_subscription(
            String,
            "/interpreted_context",
            self.context_callback,
            1, #only keep latest context message
        )
        self.status_subscriber = self.create_subscription(
            String,
            "/tour/status",
            self.status_callback,
            10,
        )

        self.get_logger().info("RAG node initialized.")
        self.robot_context = None
        self.pending_request_id = None
        self.command_status = None
        self.command_status_received = Event()
        self.navigation_requests = set()

    def publish_command(self, command, discovery_timeout=10.0):
        if command not in TOUR_COMMANDS:
            self.get_logger().warning(f"Unknown command intent: {command}")
            return
        deadline = time.monotonic() + (0.0 if command == "stop" else discovery_timeout)
        while (rclpy.ok() and time.monotonic() < deadline
               and (not self.command_publisher.get_subscription_count()
                    or not self.status_subscriber.get_publisher_count())):
            Event().wait(0.1)
        if not self.command_publisher.get_subscription_count():
            print("Tour coordinator unavailable; command was not sent. "
                  "Use the robot's physical safety controls if needed.", flush=True)
            return
        if command != "stop" and not self.status_subscriber.get_publisher_count():
            print("Tour coordinator status unavailable; command was not sent.", flush=True)
            return
        self.pending_request_id = str(uuid.uuid4())
        self.command_status = None
        self.command_status_received.clear()
        if command != "stop":
            self.navigation_requests.add(self.pending_request_id)
        msg = String()
        msg.data = json.dumps({
            "command": TOUR_COMMANDS[command],
            "request_id": self.pending_request_id,
        })
        self.command_publisher.publish(msg)
        return self.pending_request_id

    def status_callback(self, msg):
        try:
            status = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(status, dict):
            return
        if (self.pending_request_id is not None
                and status.get("request_id") == self.pending_request_id):
            self.command_status = status
            self.command_status_received.set()
        request_id = status.get("request_id")
        if isinstance(request_id, str) and request_id in self.navigation_requests:
            if status.get("error"):
                self.navigation_requests.discard(request_id)
            elif (status.get("state") in ("arrived", "tour_complete")
                  and isinstance(status.get("destination"), str) and status["destination"]):
                destination = status["destination"]
                name = DESTINATION_NAMES.get(destination, destination.replace("_", " "))
                print(f"Arrived at {name}", flush=True)
                self.navigation_requests.discard(request_id)

    def wait_for_command_status(self, command, timeout=10.0):
        self.command_status_received.wait(timeout)
        status = self.command_status
        self.pending_request_id = None
        if status is None:
            print("No response from the tour coordinator. Check pjstatus before retrying.",
                  flush=True)
        elif status.get("error"):
            print(f"Error: {status['error']}", flush=True)
        elif (command in ("start_tour", "continue_tour")
              and status.get("state") == "navigating" and status.get("destination")):
            destination = status["destination"]
            print(f"Closest POI is: {destination}, navigating to {destination}", flush=True)
        elif status.get("state") not in ("arrived", "tour_complete"):
            print("Command received by the tour coordinator.", flush=True)

    def context_callback(self, msg):
        try:
            self.robot_context = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error("Invalid JSON context received")


def main(args=None):
    rclpy.init(args=args)
    node = RAGNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = Thread(target=executor.spin, daemon=True)
    spin_thread.start()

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

            #print(question)

            # Determine the intent of the user request
            results = command_handler.match_command(question)[0]

            # QUESTION ANSWERING PIPELINE
            if results["command"] in (
                "question",
                "maybe_question",
                "negated_request"
            ):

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
                if node.publish_command(command):
                    node.wait_for_command_status(command)

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        spin_thread.join()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()