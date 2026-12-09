import os

import owlready2
from ament_index_python.packages import get_package_share_directory


def load_ewhr_world():
    """Load the merged ontology (built by `make ontology`)."""
    path = os.path.join(get_package_share_directory('startover_empty'),
                        'ontology', 'EWHR_integrated_new.owl')
    if not os.path.exists(path):
        raise FileNotFoundError(f'Missing {path}. Run `make build`.')
    owlready2.get_ontology(f'file://{path}').load()
    return owlready2.default_world
