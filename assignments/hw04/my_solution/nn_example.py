"""Small CPU-only PyTorch example using synthetic data, without a simulator.

Run from the repository root after installing the HW4 dependencies:
    python assignments/hw04/my_solution/nn_example.py

This demonstrates network sizes and PyTorch APIs. Implement your own stochastic
policy, RL losses, trajectory collection, and training loop for the homework.
"""

import torch
from torch import nn


def make_network(output_size):
    """Map eight observation features through two 32-unit hidden layers."""
    # Linear layers contain learned weights and biases. Tanh is a nonlinear
    # activation between layers; the final layer produces raw numeric outputs.
    return nn.Sequential(
        nn.Linear(8, 32),
        nn.Tanh(),
        nn.Linear(32, 32),
        nn.Tanh(),
        nn.Linear(32, output_size),
    )


def main():
    # A fixed seed makes this standalone demonstration repeatable. Your RL
    # implementation must also manage environment and action-sampling randomness.
    torch.manual_seed(0)
    torch.set_num_threads(1)
    device = torch.device('cpu')

    # Separate networks have separate parameters. They share only an architecture.
    policy_network = make_network(output_size=2).to(device)
    value_network = make_network(output_size=1).to(device)

    # Each row represents one observation. Float32 matches the network weights.
    observations = torch.randn(4, 8, dtype=torch.float32, device=device)
    with torch.no_grad():
        policy_outputs = policy_network(observations)
        value_outputs = value_network(observations)
    print(f'Device: {device}')
    print(f'Observation batch shape: {tuple(observations.shape)}')
    print(f'Raw policy output shape: {tuple(policy_outputs.shape)}')
    print(f'Value output shape: {tuple(value_outputs.shape)}')
    print('The policy outputs are not sampled or bounded actions.')

    # Toy regression ONLY: these arbitrary labels are not rewards, returns,
    # advantages, or a definition of either homework algorithm's objective.
    synthetic_targets = torch.tensor(
        [[0.0], [1.0], [-1.0], [0.5]], dtype=torch.float32, device=device,
    )
    optimizer = torch.optim.SGD(value_network.parameters(), lr=0.01)
    loss_function = nn.MSELoss()

    optimizer.zero_grad()  # Clear gradients; PyTorch otherwise accumulates them.
    predictions = value_network(observations)  # Forward pass with gradient tracking.
    loss = loss_function(predictions, synthetic_targets)  # One scalar error.
    loss.backward()  # Autograd computes gradients for the value network's weights.
    optimizer.step()  # Only this optimizer's parameters are updated.

    # no_grad() is appropriate when inspecting predictions without learning.
    with torch.no_grad():
        new_loss = loss_function(value_network(observations), synthetic_targets)
    print(f'Synthetic regression MSE before step: {loss.item():.6f}')
    print(f'Synthetic regression MSE after step:  {new_loss.item():.6f}')
    print('Only the value network was updated; the policy network was unchanged.')
    print('Example complete. Define and implement your own RL objectives for HW4.')


if __name__ == '__main__':
    main()
