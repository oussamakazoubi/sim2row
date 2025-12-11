import numpy as np


def compute_integral(derivative, phi_p, dt_c, phi_q=None, dt_p=None, order=2):
    """
    This function computes the integral of the function phi using first or second order explicit scheme.

    :param derivative: [SI] Value of derivative at t
    :type derivative: Union[float, tuple, list, numpy.ndarray]
    :param phi_p: [SI] Value of phi at t-1
    :type phi_p: Union[float, tuple, list, numpy.ndarray]
    :param dt_c: Delta t between phi_c and phi_p
    :type dt_c: float
    :param phi_q: [SI] Value of phi at t-2. default=None, mandatory only for order=2.
    :type phi_q: Union[float, tuple, list, numpy.ndarray]
    :param dt_p: Delta t between phi_p and phi_q. default=dt_c, mandatory only for order=2.
    :type dt_p: float
    :return: Value of integral at t
    :rtype: Union[float, list]
    """

    try:
        derivative = np.asarray(derivative)
        phi_p = np.asarray(phi_p)
        if order == 1:
            phi_q = 0 * np.asarray(phi_p)
            if not (derivative.shape == phi_p.shape and phi_p.shape == phi_q.shape):
                raise ValueError('Phi_p, and derivative must be of same dimension')
        elif order == 2:
            phi_p = np.asarray(phi_p)
            phi_q = np.asarray(phi_q)
            if not (derivative.shape == phi_p.shape and phi_p.shape == phi_q.shape):
                raise ValueError('Phi_p, phi_q and derivative must be of same dimension')
            try:
                dt_p = float(dt_p)
            except TypeError:
                raise TypeError(
                    "A previous time step 'dt_p' must be provided, the given value is {0}, "
                    "which in not convertible into float.".format(dt_p))
        else:
            raise ValueError("Discretization scheme order should be either 1 or 2, you tried to use {0}".format(order))
    except TypeError:
        raise TypeError('Invalid type for value of function for which to compute the integral. Please input three '
                        'scalars or three arrays (tuple, list, numpy arrays) for derivative, phi_p and phi_q')

    if order == 2:
        e_c = (2 * dt_c + dt_p) / (dt_c * (dt_p + dt_c))
        e_p = -(dt_c + dt_p) / (dt_c * dt_p)
        e_q = dt_c / (dt_p * (dt_c + dt_p))
    else:
        e_q = 0
        e_p = -1 / dt_c
        e_c = 1 / dt_c

    integral = (1 / e_c) * (derivative - e_p * phi_p - e_q * phi_q)

    if integral.shape == ():
        integral = float(integral)
    else:
        integral = list(integral)
    return integral
