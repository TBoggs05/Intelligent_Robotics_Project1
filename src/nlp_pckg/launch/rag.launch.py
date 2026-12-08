#This launch file was generated in-part with ChatGPT, using the README found in nlp_pckg/nlp_pckg. 
#THIS LAUNCH FILE IS DEPRECATED AND IS NOT INTENDED FOR USE IF IT ENDS UP SHIPPING WITH THE PROJECT. IGNORE.
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    ollama_path = os.path.expanduser('~/ollama/bin/ollama')

    venv_arg = DeclareLaunchArgument(
        'venv',
        default_value=os.path.join(os.getcwd(), '.venv'),
        description='Path to the Python virtual environment'
    )

    # Start the Ollama server
    ollama_server = ExecuteProcess(
        cmd=[ollama_path, 'serve'],
        output='screen',
        name='ollama_server'
    )

    # Wait for Ollama, then launch the RAG node
    rag_node = ExecuteProcess(
        cmd=[
            'bash',
            '-c',
            '''
            for i in $(seq 1 60); do
                if curl -fs http://localhost:11434/api/tags > /dev/null; then
                    echo "Ollama server is ready."
                    exec "$1/bin/python" -m nlp_pckg.main
                fi
                sleep 1
            done

            echo "Ollama server failed to start." >&2
            exit 1
            ''',
            'bash',
            LaunchConfiguration('venv')
        ],
        output='screen',
        name='rag_node'
    )

    return LaunchDescription([
        venv_arg,
        ollama_server,
        rag_node
    ])