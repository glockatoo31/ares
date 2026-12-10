import numpy as np

mu = np.array([1.0, 2.0])
sigma = np.array([[2.0, 0.5],
                  [0.5, 1.0]])

A = np.array([[3.0, 0.0],
              [1.0, 2.0]])

mu_exact = A @ mu
sigma_exact = A @ sigma @ A.T

np.random.seed(42)
pts = np.random.multivariate_normal(mu, sigma, size=100_000) # shape (100000, 2)
transformed_pts = (A @ pts.T).T                              # push every point through A

print("Exact Mean:    ", mu_exact)
print("Simulated Mean:", np.mean(transformed_pts, axis=0))
print("\nExact Covariance:\n", sigma_exact)
print("Simulated Covariance:\n", np.cov(transformed_pts, rowvar=False))