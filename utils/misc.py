import numpy as np

def rotate_Y_axis(vector: np.ndarray, angle: float) -> np.ndarray:

    """
    Rotate a 3D vector around the Y axis by a given angle (in radians).

    Parameters:
        vector (np.ndarray): 3D vector of shape (3,)
        angle (float): rotation angle in radians

    Returns:
        np.ndarray: rotated 3D vector
    """
    if vector.shape != (3,):
        print(vector.shape)
        raise ValueError("Vector must be dimension 3.")

    # Rotation matrix around the y-axis
    rotation_matrix = np.array([
        [np.cos(angle), 0, np.sin(angle)],
        [0, 1, 0],
        [-np.sin(angle), 0, np.cos(angle)]
    ])

    # Apply the rotation
    rotated_vector = rotation_matrix @ vector
    return rotated_vector



def Xmin_Point_circle_line_intersectionXZ(circle_center: np.ndarray,
                                          radius: float,
                                          point_line: np.ndarray,
                                          orientation_line: float):
    """
    Compute the intersection between a circle (in the X–Z plane)
    and a line defined by a point and an orientation angle.
    
    Parameters
    ----------
    circle_center : np.ndarray
        Center of the circle (3D array, only X and Z are used)
    radius : float
        Radius of the circle
    point_line : np.ndarray
        Point through which the line passes (3D array, only X and Z are used)
    orientation_line : float
        Angle in radians between the line and the X-axis (0 = parallel to X)
    
    Returns
    -------
    np.ndarray or None
        The 3D intersection point with the smallest X-coordinate,
        or None if there is no real intersection.
    """

    # Extract coordinates (we only care about X and Z)
    Xc, _, Zc = circle_center
    X0, _, Z0 = point_line
    
    # Line direction vector based on orientation
    dx = np.cos(orientation_line)
    dz = np.sin(orientation_line)

    # Coefficients of the quadratic equation a*t^2 + b*t + c = 0
    a = dx**2 + dz**2
    b = 2 * (dx * (X0 - Xc) + dz * (Z0 - Zc))
    c = (X0 - Xc)**2 + (Z0 - Zc)**2 - radius**2

    # Discriminant
    delta = b**2 - 4*a*c

    if delta < 0:
        # No real intersection
        return None

    # Two possible parameter values
    t1 = (-b + np.sqrt(delta)) / (2*a)
    t2 = (-b - np.sqrt(delta)) / (2*a)

    # Corresponding intersection points (keep Y from input)
    P1 = np.array([X0 + t1*dx, point_line[1], Z0 + t1*dz])
    P2 = np.array([X0 + t2*dx, point_line[1], Z0 + t2*dz])

    # Return the point with the largest X value
    return P1 if P1[0] <= P2[0] else P2


def Xmax_Point_circle_line_intersectionXZ(circle_center: np.ndarray,
                                          radius: float,
                                          point_line: np.ndarray,
                                          orientation_line: float):
    """
    Compute the intersection between a circle (in the X–Z plane)
    and a line defined by a point and an orientation angle.
    
    Parameters
    ----------
    circle_center : np.ndarray
        Center of the circle (3D array, only X and Z are used)
    radius : float
        Radius of the circle
    point_line : np.ndarray
        Point through which the line passes (3D array, only X and Z are used)
    orientation_line : float
        Angle in radians between the line and the X-axis (0 = parallel to X)
    
    Returns
    -------
    np.ndarray or None
        The 3D intersection point with the largest X-coordinate,
        or None if there is no real intersection.
    """

    # Extract coordinates (we only care about X and Z)
    Xc, _, Zc = circle_center
    X0, _, Z0 = point_line
    
    # Line direction vector based on orientation
    dx = np.cos(orientation_line)
    dz = np.sin(orientation_line)

    # Coefficients of the quadratic equation a*t^2 + b*t + c = 0
    a = dx**2 + dz**2
    b = 2 * (dx * (X0 - Xc) + dz * (Z0 - Zc))
    c = (X0 - Xc)**2 + (Z0 - Zc)**2 - radius**2

    # Discriminant
    delta = b**2 - 4*a*c

    if delta < 0:
        # No real intersection
        return None

    # Two possible parameter values
    t1 = (-b + np.sqrt(delta)) / (2*a)
    t2 = (-b - np.sqrt(delta)) / (2*a)

    # Corresponding intersection points (keep Y from input)
    P1 = np.array([X0 + t1*dx, point_line[1], Z0 + t1*dz])
    P2 = np.array([X0 + t2*dx, point_line[1], Z0 + t2*dz])

    # Return the point with the largest X value
    return P1 if P1[0] >= P2[0] else P2



def Xmax_Point_circle_line_intersectionXY(circle_center: np.ndarray,
                                          radius: float,
                                          point_line: np.ndarray,
                                          orientation_line: float):
    """
    Compute the intersection between a circle (in the X–Y plane)
    and a line defined by a point and an orientation angle.
    
    Parameters
    ----------
    circle_center : np.ndarray
        Center of the circle (3D array, only X and Y are used)
    radius : float
        Radius of the circle
    point_line : np.ndarray
        Point through which the line passes (3D array, only X and Y are used)
    orientation_line : float
        Angle in radians between the line and the X-axis (0 = parallel to X)
    
    Returns
    -------
    np.ndarray or None
        The 3D intersection point with the largest X-coordinate,
        or None if there is no real intersection.
    """

    # Extract coordinates (we only care about X and Z)
    Xc,Yc, _ = circle_center
    X0,Y0, _ = point_line
  
    # Line direction vector based on orientation
    dx = np.cos(orientation_line)
    dy = np.sin(orientation_line)

    # Coefficients of the quadratic equation a*t^2 + b*t + c = 0
    a = dx**2 + dy**2
    b = 2 * (dx * (X0 - Xc) + dy * (Y0 - Yc))
    c = (X0 - Xc)**2 + (Y0 - Yc)**2 - radius**2

    # Discriminant
    delta = b**2 - 4*a*c

    if delta < 0:
        # No real intersection
        return None

    # Two possible parameter values
    t1 = (-b + np.sqrt(delta)) / (2*a)
    t2 = (-b - np.sqrt(delta)) / (2*a)

    # Corresponding intersection points (keep Y from input)
    P1 = np.array([X0 + t1*dx, Y0 + t1*dy, point_line[2] ])
    P2 = np.array([X0 + t2*dx, Y0 + t2*dy, point_line[2] ])

    # Return the point with the largest X value
    return P1 if P1[0] >= P2[0] else P2





def Xmax_Point_sphere_2points_line_intersection(circle_center: np.ndarray, 
                                                radius: float, 
                                                point1_line: np.ndarray,
                                                point2_line: np.ndarray):
    
    """
    Compute the intersection point with the largest X-coordinate
    between a sphere  and a line through two points.

    Parameters
    ----------
    circle_center : np.ndarray
        Center of the sphere (3D array)
    radius : float
        Radius of the sphere
    point1_line : np.ndarray
        Point 1 through which the line passes (3D array)
    point2_line : np.ndarray
        Point 2 through which the line passes (3D array)
 
    Returns
    -------
    np.ndarray or None
        The 3D intersection point with the largest X-coordinate,
        or None if there is no real intersection.
    """    
    
    C1 = np.array(circle_center, dtype=float)
    P1 = np.array(point1_line, dtype=float)
    P2 = np.array(point2_line, dtype=float)
    
    d = P2 - P1  # direction vector of the line

    A = np.dot(d, d)
    B = 2 * np.dot(d, P1 - C1)
    C = np.dot(P1 - C1, P1 - C1) - radius**2

    D = B**2 - 4*A*C

    if D < 0.0:
        raise ValueError("No real intersection between line and sphere.")
    D = max(D, 0.0)

    sqrtD = np.sqrt(D)
    t1 = (-B + sqrtD) / (2*A)
    t2 = (-B - sqrtD) / (2*A)

    P_int1 = np.array(P1 + t1 * d)
    P_int2 = np.array(P1 + t2 * d)

    # Select the one with the largest X
    # Return the point with the largest X value
    return P_int1 if P_int1[0] >= P_int2[0] else P_int2




def Xmax_Point_circle_2points_line_intersectionXZ(circle_center: np.ndarray, 
                                                  radius: float, 
                                                  point1_line: np.ndarray,
                                                  point2_line: np.ndarray):
    """
    Compute the intersection point with the largest X-coordinate
    between a circle (in the XZ plane) and a line through two points.

    Parameters
    ----------
    circle_center : np.ndarray
        Center of the circle (3D array, only X and Z are used)
    radius : float
        Radius of the circle
    point1_line : np.ndarray
        Point 1 through which the line passes (3D array, only X and Z are used)
    point2_line : np.ndarray
        Point 2 through which the line passes (3D array, only X and Z are used)
 
    Returns
    -------
    np.ndarray or None
        The 3D intersection point with the largest X-coordinate,
        or None if there is no real intersection.
    """

    # Extract coordinates (we only care about X and Z)
    x_c, _, z_c = circle_center
    x1, _, z1 = point1_line
    x2, _, z2 = point2_line


    dx = x2 - x1
    dz = z2 - z1

    # Coefficients of the quadratic equation
    A = dx**2 + dz**2
    B = 2 * (dx * (x1 - x_c) + dz * (z1 - z_c))
    C = (x1 - x_c)**2 + (z1 - z_c)**2 - radius**2

    # Discriminant
    D = B**2 - 4*A*C

    if D < 0.:
        raise ValueError("No real intersection between line and circle.")
    D = max(D, 0.0)  # avoid small negative due to rounding

    sqrtD = np.sqrt(D)

    # Two possible intersection parameters
    t1 = (-B + sqrtD) / (2*A)
    t2 = (-B - sqrtD) / (2*A)

    # Corresponding points
    X1, Z1 = x1 + t1*dx, z1 + t1*dz
    X2, Z2 = x1 + t2*dx, z1 + t2*dz
    
    # Corresponding intersection points (with null Y component)
    P1 = np.array([X1, 0.0 ,Z1])
    P2 = np.array([X2, 0.0, Z2])
    
    # Return the point with the largest X
    return P1 if P1[0] >= P2[0] else P2



def line_line_intersectionXZ(Pt1: np.ndarray, orientation1: float,
                             Pt2: np.ndarray, orientation2: float):
    """
    Compute the intersection between two lines in the X–Z plane.
    
    Each line is defined by:
      - a point (3D np.ndarray, using X and Z)
      - an orientation angle relative to the X-axis.
    
    Parameters
    ----------
    Pt1 : np.ndarray
        Point on the first line (3D array)
    orientation1 : float
        Angle (in radians) of the first line relative to the X-axis
    Pt2 : np.ndarray
        Point on the second line (3D array)
    orientation2 : float
        Angle (in radians) of the second line relative to the X-axis
    
    Returns
    -------
    np.ndarray or None
        Intersection point as a 3D NumPy array [X, Y, Z],
        or None if the lines are parallel (no unique intersection).
    """

    # Extract coordinates (we work in X–Z plane)
    X1, _, Z1 = Pt1
    X2, _, Z2 = Pt2

    # Direction vectors
    d1 = np.array([np.cos(orientation1), np.sin(orientation1)])
    d2 = np.array([np.cos(orientation2), np.sin(orientation2)])

    # Solve the system:
    # X1 + t1*d1x = X2 + t2*d2x
    # Z1 + t1*d1z = Z2 + t2*d2z
    # → 2 equations, 2 unknowns (t1 and t2)

    A = np.array([[d1[0], -d2[0]],
                  [d1[1], -d2[1]]])
    b = np.array([X2 - X1, Z2 - Z1])

    # Check if lines are parallel (determinant near zero)
    det = np.linalg.det(A)
    if abs(det) < 1e-10:
        return None  # parallel or almost parallel lines

    # Solve for t1 and t2
    t1, t2 = np.linalg.solve(A, b)

    # Compute intersection point using the first line
    X_int = X1 + t1 * d1[0]
    Z_int = Z1 + t1 * d1[1]

    # Return full 3D coordinate (keep Y from line 1)
    return np.array([X_int, Pt1[1], Z_int])


def angle_intersection2spheres(C1, C2, r1, r2):
    """
    Compute the angle C1PC2 where P is an intersection point 
    between two spheres with centers C1 and C2 and radius r1 and r2
    
    Parameters
    ----------
    C1, C2 : array-like (3,)
        Coordinnates of the spheres centers.
    r1, r2 : float
        raduis of the sphere

    Return
    --------
    angle : float
        Angle en radians between C1P and C2P.
    """
    C1, C2 = np.array(C1), np.array(C2)
    d = np.linalg.norm(C2 - C1)
    
    # Check the intersection
    if d > r1 + r2 or d < abs(r1 - r2):
        raise ValueError("The two spheres do not intersect !")
    
    # Formulae of the angle cosine
    cos_angle = (r1**2 + r2**2 - d**2) / (2 * r1 * r2)
    
    # Clamp pour avoid numerical errors due to round-off errors
    cos_angle = np.clip(cos_angle, -1.0, 1.0)
    
    return np.arccos(cos_angle)


def angle_3points(P1, P2, P3):
    """
    Compute the angle P1–P2–P3 in 3D space.
    
    The angle is measured at vertex P2, between the vectors:
        v1 = P1 - P2
        v2 = P3 - P2
    
    Parameters
    ----------
    P1, P2, P3 : array-like of shape (3,)
        Cartesian coordinates of the three points in 3D space.
    
    Returns
    -------
    angle : float
        The angle in radians between vectors (P1 - P2) and (P3 - P2).
    
    Notes
    -----
    - The result is always in the range [0, π].
    - You can convert it to degrees using np.degrees(angle).
    """
    
    # Convert inputs to numpy arrays
    P1, P2, P3 = np.array(P1, dtype=float), np.array(P2, dtype=float), np.array(P3, dtype=float)
    
    # Compute vectors from vertex P2
    v1 = P1 - P2
    v2 = P3 - P2
    
    # Compute vector norms (lengths)
    norm_v1 = np.linalg.norm(v1)
    norm_v2 = np.linalg.norm(v2)
    
    # Safety check to avoid division by zero
    if norm_v1 == 0 or norm_v2 == 0:
        raise ValueError("Two or more points coincide; angle is undefined.")
    
    # Compute cosine of the angle using the dot product formula
    cos_angle = np.dot(v1, v2) / (norm_v1 * norm_v2)
    
    # Clamp to [-1, 1] to avoid rounding errors from floating point arithmetic
    cos_angle = np.clip(cos_angle, -1.0, 1.0)
    
    # Compute and return the angle in radians
    return np.arccos(cos_angle)


def distance_via_angle(P1P2, P2P3, angle):
    """
    For a segment chain P1-P2-P3, compute the straight-line distance
    between P1 and P3, knowing the two segment lengths and
    the included angle at P2.
    
    Parameters
    ----------
    P1P2 : float
        Distance between points P1 and P2.
    P2P3 : float
        Distance between points P2 and P3.
    angle : float
        Angle (in radians) at vertex P2 between segments P1P2 and P2P3.
    
    Returns
    -------
    float
        Direct distance between P1 and P3.
    
    Notes
    -----
    Formula used (Law of Cosines):
        P1P3 = sqrt(P1P2² + P2P3² - 2 * P1P2 * P2P3 * cos(angle))
    """
    # Compute distance using the cosine law
    dist=np.real_if_close(
        np.sqrt(P1P2**2 + P2P3**2 - 2 * P1P2 * P2P3 * np.cos(angle)),
        tol=1e-9)
    return dist


def circle_intersection_2spheres(C1, C2, r1, r2):
    """
    Compute the intersection circle between two spheres
    
    Return centre, radius and normal vector
    """
    C1, C2 = np.array(C1, dtype=float), np.array(C2, dtype=float)
    d = np.linalg.norm(C2 - C1)
    
    # Vérification
    if d > r1 + r2 or d < abs(r1 - r2):
        return []
    
    # Distance at the centre of the circle from C1
    x = (r1**2 - r2**2 + d**2) / (2 * d)
    # Radius of the circle
    #print(r1**2 - x**2)
    rc2 = r1**2 - x**2
    if (rc2 < 0 ) :
        if (rc2 > -1e-9 ) :
            rc2= 0.0
        else :
            return []
    rc = np.real_if_close(np.sqrt(rc2),tol=1e-9)
    #print(rc)
    # Normal and centre of the circle
    n = (C2 - C1) / d  # direction between the centres
    O = C1 + x * n     # centre of the circle
    
    return {
        "centre": np.array(O),
        "radius": rc,
        "normal": np.array(n),
    }


def circle_plane_intersection(Cc, nc, rc, P, np_norm, tol=1e-12):
    """
    Compute intersection points between a 3D circle and a plane.

    Parameters
    ----------
    Cc : array-like, shape (3,)
        Center of the circle.
    nc : array-like, shape (3,)
        Normal of the circle's plane (need not be unit length).
    rc : float
        Radius of the circle.
    P : array-like, shape (3,)
        A point on the plane.
    np_norm : array-like, shape (3,)
        Normal of the plane (need not be unit length).
    tol : float
        Numerical tolerance.

    Returns
    -------
    list of numpy.ndarray or None
        - []        : no real intersection
        - [X]       : one point (tangent)
        - [X1, X2]  : two intersection points
        - None      : the plane is coplanar with the circle (infinite intersections)
    """
    # Cc = np.asarray(Cc, dtype=float).ravel()
    # nc = np.asarray(nc, dtype=float).ravel()
    # P  = np.asarray(P, dtype=float).ravel()
    # npn = np.asarray(np_norm, dtype=float).ravel()
    Cc = np.array(Cc)
    nc = np.array(nc)
    P  = np.array(P)
    npn = np.array(np_norm)
    
    # Normalize normals for stability
    n_c_norm = np.linalg.norm(nc)
    n_p_norm = np.linalg.norm(npn)
    if n_c_norm < tol or n_p_norm < tol:
        raise ValueError("Circle normal and plane normal must be non-zero.")
    n_c = nc / n_c_norm
    n_p = npn / n_p_norm

    # Direction of intersection line between the two planes:
    d = np.cross(n_c, n_p)
    d_norm = np.linalg.norm(d)

    # If d is (near) zero => planes are parallel (or coincident)
    if d_norm < tol:
        # Check distance between planes along the circle normal:
        dist = abs(np.dot(P - Cc, n_c))
        if dist > tol:
            # Parallel distinct planes -> no intersection
            return []
        else:
            # Coplanar -> the entire circle lies in the plane
            return None

    # Compute one point X0 that belongs to both planes.
    # We solve for alpha, beta in X0 = alpha * n_c + beta * n_p
    # so that n_c·X0 = n_c·Cc and n_p·X0 = n_p·P.
    # This works because d is orthogonal to both n_c and n_p,
    # so adding any multiple of d does not change the dot products.
    M = np.array([[np.dot(n_c, n_c), np.dot(n_c, n_p)],
                  [np.dot(n_p, n_c), np.dot(n_p, n_p)]], dtype=float)

    b = np.array([np.dot(n_c, Cc), np.dot(n_p, P)], dtype=float)

    # Solve for [alpha, beta]
    try:
        alpha_beta = np.linalg.solve(M, b)
    except np.linalg.LinAlgError:
        # Numerically degenerate (shouldn't happen because we tested d_norm),
        # treat as no intersection.
        return []

    X0 = alpha_beta[0] * n_c + alpha_beta[1] * n_p
    # Now parametric line of intersection: X(t) = X0 + t * d_unit
    d_unit = d / d_norm

    # Solve intersection with circle: |X(t) - Cc|^2 = rc^2
    v = X0 - Cc
    a = np.dot(d_unit, d_unit)  # =1 because d_unit is unit, but keep general
    b_q = 2.0 * np.dot(d_unit, v)
    c_q = np.dot(v, v) - rc**2

    discr = b_q**2 - 4.0 * a * c_q

    if discr < -tol:
        return []  # no real intersection
    discr = max(discr, 0.0)

    sqrtD = np.sqrt(discr)
    t1 = (-b_q + sqrtD) / (2.0 * a)
    t2 = (-b_q - sqrtD) / (2.0 * a)

    P1 = X0 + t1 * d_unit
    P2 = X0 + t2 * d_unit
    

    # If discriminant ~ 0 then tangent (single point)
    if np.isclose(discr, 0.0, atol=tol):
        return np.array([P1])

    # Return the two distinct points (order arbitrary)
    return np.array([P1, P2])
    
    
    
def invert_y_component(vectors):
    """
    Return a copy of the input 3D vectors with the second component (Y) negated.

    Parameters
    ----------
    vectors : array-like of shape (N, 3)
        List or numpy array of 3D vectors.

    Returns
    -------
    np.ndarray of shape (N, 3)
        Copy of vectors with Y component sign flipped.
    """
    arr = np.asarray(vectors, dtype=float)  # ensure NumPy array
    res = arr.copy()
    res[:, 1] *= -1                         # flip the 2nd (Y) component
    return res


def Xmin_Point_intersection_circleXY_sphere(C_c, r_c, C_s, r_s):
    """
    Compute the intersection points between a circle (in the XY plane)
    and a sphere, and return the point with the minimal X coordinate.

    Parameters
    ----------
    C_c : array-like, shape (3,)
        Center of the circle [x_c, y_c, z_c].
    r_c : float
        Radius of the circle.
    C_s : array-like, shape (3,)
        Center of the sphere [x_s, y_s, z_s].
    r_s : float
        Radius of the sphere.
    tol : float
        Numerical tolerance.

    Returns
    -------
    point_minX : np.ndarray or None
        The 3D point with minimal X among intersections, or None if no intersection.
    """

    C_c = np.array(C_c, dtype=float)
    C_s = np.array(C_s, dtype=float)

    # Relative center of the sphere to the circle
    dx, dy, dz = C_s - C_c

    # Equation from substituting circle param into sphere equation:
    # (x_c + r_c*cosθ - x_s)^2 + (y_c + r_c*sinθ - y_s)^2 + (z_c - z_s)^2 = r_s^2
    # Simplify to form: A*cosθ + B*sinθ + C = 0

    A = - 2 * r_c * dx
    B = - 2 * r_c * dy
    C = dx**2 + dy**2 + dz**2 + r_c**2 - r_s**2

    R = np.hypot(A, B)
    if R < 1.e-9:
        # Degenerate case: sphere center aligned vertically with circle center
        return None

    # Equation: R*cos(θ - φ) + C = 0
    phi = np.arctan2(B, A)
    val = -C / R

    # Check if intersection exists
    if abs(val) > 1:
        print("abs(-C/R)>1 => no intersection", val)
        return None  # no intersection

    # Two possible intersection angles
    theta1 = phi + np.arccos(val)
    theta2 = phi - np.arccos(val)

    # Compute corresponding points
    points = []
    for theta in [theta1, theta2]:
        x = C_c[0] + r_c * np.cos(theta)
        y = C_c[1] + r_c * np.sin(theta)
        z = C_c[2]
        points.append(np.array([x, y, z]))

    # Return the one with minimal X
    if len(points) == 0:
        return None
    return min(points, key=lambda p: p[0])


def Ymin_Point_intersection_circleXY_sphere(C_c, r_c, C_s, r_s):
    """
    Compute the intersection points between a circle (in the XY plane)
    and a sphere, and return the point with the minimal X coordinate.

    Parameters
    ----------
    C_c : array-like, shape (3,)
        Center of the circle [x_c, y_c, z_c].
    r_c : float
        Radius of the circle.
    C_s : array-like, shape (3,)
        Center of the sphere [x_s, y_s, z_s].
    r_s : float
        Radius of the sphere.
    tol : float
        Numerical tolerance.

    Returns
    -------
    point_minX : np.ndarray or None
        The 3D point with minimal X among intersections, or None if no intersection.
    """

    C_c = np.array(C_c, dtype=float)
    C_s = np.array(C_s, dtype=float)

    # Relative center of the sphere to the circle
    dx, dy, dz = C_s - C_c

    # Equation from substituting circle param into sphere equation:
    # (x_c + r_c*cosθ - x_s)^2 + (y_c + r_c*sinθ - y_s)^2 + (z_c - z_s)^2 = r_s^2
    # Simplify to form: A*cosθ + B*sinθ + C = 0

    A = - 2 * r_c * dx
    B = - 2 * r_c * dy
    C = dx**2 + dy**2 + dz**2 + r_c**2 - r_s**2

    R = np.hypot(A, B)
    if R < 1.e-9:
        # Degenerate case: sphere center aligned vertically with circle center
        return None

    # Equation: R*cos(θ - φ) + C = 0
    phi = np.arctan2(B, A)
    val = -C / R

    # Check if intersection exists
    if abs(val) > 1:
        return None  # no intersection

    # Two possible intersection angles
    theta1 = phi + np.arccos(val)
    theta2 = phi - np.arccos(val)

    # Compute corresponding points
    points = []
    for theta in [theta1, theta2]:
        x = C_c[0] + r_c * np.cos(theta)
        y = C_c[1] + r_c * np.sin(theta)
        z = C_c[2]
        points.append(np.array([x, y, z]))
      

    # Return the one with minimal X
    if len(points) == 0:
        return None
    return min(points, key=lambda p: p[1])



def Zmax_Point_circle_line_intersectionXZ(Cc, rc, P, angle_rad, tol=1e-12):
    
    """
    Compute the intersection point (with maximal Z)
    between a circle (center Cc, radius rc)
    and a line defined by point P and angle (in radian)
    in the XZ plane.

    Parameters
    ----------
    Cc : array-like of shape (3,)
        Center of the circle (only X and Z are used).
    rc : float
        Radius of the circle.
    P : array-like of shape (3,)
        A point on the line (only X and Z are used).
    angle_deg : float
        Angle (in degrees) of the line in the XZ plane.
        Measured from X-axis toward +Z.
    tol : float
        Numerical tolerance.

    Returns
    -------
    np.ndarray or None
        3D coordinates [x, y, z] of the intersection point
        with maximal Z.
        Returns None if there is no intersection.
    """
    # Ensure numpy arrays
    Cc = np.asarray(Cc, dtype=float).ravel()
    P  = np.asarray(P, dtype=float).ravel()

    # Extract XZ coordinates
    xc, zc = Cc[0], Cc[2]
    xp, zp = P[0], P[2]

    # Direction of the line in XZ
    # WARNING (X,Z) is an indirect frame
    dx = np.cos(-angle_rad)
    dz = np.sin(-angle_rad)

    # Quadratic coefficients for intersection
    a = 1.0
    b = 2 * (dx*(xp - xc) + dz*(zp - zc))
    c = - rc**2 + (xp - xc)**2 + (zp - zc)**2

    discr = b**2 - 4*a*c

    if discr < -tol:
        return None  # No intersection

    discr = max(discr, 0.0)
    sqrtD = np.sqrt(discr)

    # Parameters of the two potential intersection points
    t1 = (-b + sqrtD) / (2 * a)
    t2 = (-b - sqrtD) / (2 * a)

    # Compute corresponding points (3D)
    pts = []
    for t in [t1, t2]:
        x = xp + t * dx
        z = zp + t * dz
        pts.append(np.array([x, P[1], z]))

    # If tangent: single intersection
    if np.isclose(discr, 0.0, atol=tol):
        return pts[0]

    # Select the point with maximal Z coordinate
    z_values = [p[2] for p in pts]
    idx_max = np.argmax(z_values)
    return pts[idx_max]


def Zmax_Point_circle_circle_intersectionXZ(C1, r1, C2, r2, tol=1e-12):
    """
    Compute the intersection point (with maximal Z)
    between two circles in the XZ plane.

    Parameters
    ----------
    C1 : array-like of shape (3,)
        Center of the first circle (only X and Z used).
    r1 : float
        Radius of the first circle.
    C2 : array-like of shape (3,)
        Center of the second circle (only X and Z used).
    r2 : float
        Radius of the second circle.
    tol : float
        Numerical tolerance.

    Returns
    -------
    np.ndarray or None
        3D point [x, y, z] with maximal Z coordinate.
        Returns None if no intersection exists.
    """
    # Convert to flat arrays
    C1 = np.asarray(C1, dtype=float).ravel()
    C2 = np.asarray(C2, dtype=float).ravel()

    # Extract XZ coordinates
    x1, z1 = C1[0], C1[2]
    x2, z2 = C2[0], C2[2]

    # Distance between circle centers (in XZ)
    dx = x2 - x1
    dz = z2 - z1
    d = np.hypot(dx, dz)

    # Check if circles intersect
    if d > (r1 + r2) or d < abs(r1 - r2) or d < tol:
        # No intersection (too far apart, one inside another, or same center)
        return None

    # Distance from C1 to the line of intersection along the center line
    a = (r1**2 - r2**2 + d**2) / (2 * d)
    h_sq = r1**2 - a**2
    if h_sq < -tol:
        return None
    h = np.sqrt(max(h_sq, 0.0))

    # Base point (projection of intersection line onto center line)
    x0 = x1 + a * dx / d
    z0 = z1 + a * dz / d

    # Two possible intersection points (perpendicular offset)
    rx = -dz * (h / d)
    rz = dx * (h / d)

    P1 = np.array([x0 + rx, C1[1], z0 + rz])
    P2 = np.array([x0 - rx, C1[1], z0 - rz])

    # If tangent (only one point)
    if np.isclose(h, 0.0, atol=tol):
        return P1

    # Return the one with maximal Z
    return P1 if P1[2] >= P2[2] else P2