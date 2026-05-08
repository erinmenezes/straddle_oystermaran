
import numpy as np
import shapely.geometry as sg
import shapely.plotting as sp
import matplotlib.pyplot as plt

basket_l = 0.85
basket_w = 0.55

basket_form = sg.Polygon([(basket_w/2, -basket_l/2), (-basket_w/2, -basket_l/2), (-basket_w/2, basket_l/2), (basket_w/2, basket_l/2)])
left_hull_form = np.array([[0.1, 1], [0.15, 0.4], [0.15, -0.7], [0.1, -0.9], [0, -1], [-0.1, -0.9], [-0.17, -0.4], [-0.17, 0.4], [-0.1, 0.75]]) # left side 
right_hull_form = np.array([[-left_hull_form[i][0], left_hull_form[i][1]] for i in range(len(left_hull_form))]) # right side (mirror of left)
left_hull= sg.Polygon(left_hull_form + np.array([-0.4572, 0]))
right_hull= sg.Polygon(right_hull_form + np.array([0.4572, 0]))


# plot shapes with shapely
fig, ax = plt.subplots()
# fig size
fig.set_size_inches(10, 8)
sp.plot_polygon(basket_form, ax=ax, color='grey', linewidth=2, linestyle='--')
# make the border black dashed, but the inside yellow 
sp.plot_polygon(left_hull, ax=ax, color='gold', linewidth=1, linestyle='--', edgecolor='black') 
sp.plot_polygon(right_hull, ax=ax, color='gold', linewidth=1, linestyle='--', edgecolor='black')
plt.axis('equal')

# plot over an image
img = plt.imread('topFlippy.png') # size 350 x 458 pixels
ax.imshow(img, extent=[-0.75, 0.75, -1, 1], aspect='equal')

plt.show()
