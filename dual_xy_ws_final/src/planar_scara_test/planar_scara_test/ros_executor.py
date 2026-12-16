
from rclpy.executors import SingleThreadedExecutor

def executor_for(node):

    executor = node.executor

    if executor is None:

        executor = getattr(
            node, "_private_scara_executor", None
        )

        if executor is None:
            executor = SingleThreadedExecutor(
                context=node.context
            )
            node._private_scara_executor = executor

        executor.add_node(node)

    return executor
