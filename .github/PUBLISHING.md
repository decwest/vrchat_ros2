# Publishing the English manual

The Documentation workflow builds Sphinx on documentation changes. Pushes and pull requests only validate the manual. To preview it locally, follow the [README](../README.md#documentation).

## First publication

1. Review the visibility of all branches, previous media, commit metadata and Actions logs before making the repository public. Confirm the rights to publish the screenshot and any recordings in history.
2. Merge the reviewed documentation and code into `main`. Check that the default clone in the first drive guide includes `samples/turtlebot3_burger.py`. Verify ROS and documentation checks on the release commit.
3. After approval and publication of the repository, open **Settings → Pages → Build and deployment**. Set **Source** to **GitHub Actions**. Restrict the `github-pages` environment to `main`.
4. In **Actions → Documentation → Run workflow**, select `main`. Only a manual run on public `main` uploads and deploys the built HTML. Check the commit SHA in the run.
5. Open the deployment URL from the workflow. The expected address is https://decwest.github.io/vrchat_ros2/ with the current repository name and default domain. Verify the screenshot, the Burger instructions, the license and a search for `VelocityControl`. Check a direct link to `guide/sensors.html#rviz2`.
6. Once the site is live, change the README's Documentation link from `#documentation` to the verified site URL. Keep the relative guide links for offline readers.

## Updates

Repeat steps 4 and 5 for each approved update. If a publication needs correction, revert the affected documentation on `main`, validate the build and run the workflow again. The last deployed site stays in place until another deployment succeeds.

See [GitHub Pages custom workflows](https://docs.github.com/en/pages/getting-started-with-github-pages/using-custom-workflows-with-github-pages).
