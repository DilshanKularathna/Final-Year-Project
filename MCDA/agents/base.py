from abc import ABC, abstractmethod
from models import CandidateAction, EnvironmentContext


class BaseEvaluatorAgent(ABC):
    """Abstract Base Class for all specialized evaluation nodes in the graph."""

    def __init__(self, name: str, criterion_key: str):
        self.name = name
        self.criterion_key = criterion_key

    @abstractmethod
    def evaluate(
        self, action: CandidateAction, context: EnvironmentContext
    ) -> float:
        """Returns a normalized score between 0.0 (Worst) and 1.0 (Best)."""
        pass